/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "spline_plane_face.hh"
#include "affine_rim_recovery.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_quadric.hh"
#include "SOL_uv_arrangement.hh"
#include "boundary_interface.hh"
#include "id_index.hh"
#include "line_plane_root.hh"
#include "native_endpoint_jet.hh"
#include "planar_projection.hh"
#include "quadric_factor.hh"
#include "regular_surface_cuts.hh"
#include "shared_spline_regions.hh"
#include "cone_chart.hh"
#include "spline_chart_boundary.hh"
#include "spline_identity.hh"
#include "spline_plane_internal.hh"
#include "spline_sweep.hh"
#include "straight_trim_crossing.hh"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>

namespace blender::solid {
namespace {
using detail::exact::Expansion;
using detail::exact::product_sum_sign;
constexpr double uv_tolerance = 1e-10;

void require(bool condition, const char *message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Dropping one world coordinate is injective on a plane when the omitted
// normal component is nonzero. It lets clipping use the original coefficients
// without dividing by a scale or determinant from the stored planar UV frame.
struct PlaneProjection {
  int omitted;

  int axis(int i) const
  {
    return (omitted + 1 + i) % 3;
  }

  Vec3 project(Vec3 point) const
  {
    return {point[axis(0)], point[axis(1)], 0};
  }
};

PlaneProjection plane_projection(const Surface &plane)
{
  long double maximum = 0;
  int omitted = -1;
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3, k = (i+2)%3;
    const auto determinant = detail::exact::product_sum(
        {{plane.u[j],plane.v[k]}, {-plane.u[k],plane.v[j]}});
    require(bool(determinant),"Planar trim projection exceeded exact arithmetic");
    const long double magnitude = std::abs(determinant->back());
    if (magnitude > maximum) {
      maximum = magnitude;
      omitted = i;
    }
  }
  require(omitted >= 0,"Planar trim projection needs a regular plane");
  return {omitted};
}

struct ClipWork {
  size_t visits, coefficients, predicates;
  bool charge_root_work = false;
  void visit(size_t count = 1)
  {
    require(predicates >= count,"Spline face pair exhausted its exact attachment budget");
    predicates -= count;
  }
};

enum class TangentMaterialContact { Unproved, External, Overlapping };

/** Certify the material sides of a one-sided spline/plane tangency. The isoline
 * search already proved a positive transverse factor for the plane height.
 * On a single quadratic fixed span its interior double root fixes the
 * half-space. Exact projected derivatives certify the material sides. */
TangentMaterialContact spline_plane_tangent_contact(const Face &spline_face,
                                                   const Face &plane_face,
                                                   const RationalBSplineSurface &spline,
                                                   const Surface &plane,
                                                   const SplineSurfacePlaneSections &discovery,
                                                   PlaneProjection projection,
                                                   ClipWork &work)
{
  if (discovery.isolines.size() != 1) return TangentMaterialContact::Unproved;
  const auto &section = discovery.isolines.front();
  const int fixed = section.fixed_axis, varying = 1 - fixed;
  const std::array degrees{spline.u_degree, spline.v_degree};
  const std::array counts{spline.u_count, spline.v_count};
  const std::array knots{&spline.u_knots, &spline.v_knots};
  if (degrees[fixed] != 2 || degrees[varying] < 1 ||
      degrees[varying] > detail::max_exact_spline_degree ||
      !section.root.tangent || section.root.lower != section.root.upper)
  {
    return TangentMaterialContact::Unproved;
  }
  if (counts[fixed] != degrees[fixed] + 1 ||
      (*knots[fixed])[degrees[fixed]] != knots[fixed]->front() ||
      (*knots[fixed])[counts[fixed]] != knots[fixed]->back())
  {
    return TangentMaterialContact::Unproved;
  }
  const double start = knots[fixed]->front(), end = knots[fixed]->back();
  const double root = section.root.parameter, low = root - start, high = end - root;
  if (!(start < root && root < end) ||
      product_sum_sign({{root}, {-start}, {-low}}) != 0 ||
      product_sum_sign({{end}, {-root}, {-high}}) != 0)
  {
    return TangentMaterialContact::Unproved;
  }
  const auto control_index = [&](size_t i, size_t j) {
    return fixed == 0 ? j * spline.u_count + i : i * spline.u_count + j;
  };
  const auto &transverse_knots = *knots[varying];
  const size_t degree = degrees[varying];
  const auto begin = transverse_knots.begin() + degree;
  const auto finish = transverse_knots.begin() + counts[varying] + 1;
  const auto [minimum, maximum] = section.varying_interval;
  const size_t first_span = std::upper_bound(begin, finish, minimum) - transverse_knots.begin() - 1;
  const size_t last_span = std::lower_bound(begin, finish, maximum) - transverse_knots.begin() - 1;
  const size_t first_control = first_span - degree;
  // Only the active transverse controls belong to the proved positive factor.
  Curve corner;
  corner.origin = spline.poles[control_index(0, first_control)];
  const auto side = detail::exact::line_plane_sign(plane, corner, 0);
  if (!side || !*side) return TangentMaterialContact::Unproved;

  // At the fixed root, identical weight profiles give all active rows the
  // same positive denominator. The transverse curve is then polynomial.
  const std::array weights{spline.weights[control_index(0, first_control)],
                           spline.weights[control_index(1, first_control)],
                           spline.weights[control_index(2, first_control)]};
  const bool rational = weights[0] != weights[1] || weights[1] != weights[2];
  const std::array unit_weights{1., 1., 1.};
  const auto &ordinate_weights = rational ? weights : unit_weights;
  const auto weight = detail::quadratic_bezier_value_slope({1,1,1}, ordinate_weights, low, high);
  if (!weight || weight->value.back() <= 0) return TangentMaterialContact::Unproved;

  using ProjectedControl = std::array<Expansion, 2>;
  const size_t count = last_span - first_control + 1;
  std::vector<ProjectedControl> position(count), along_fixed(count);
  for (size_t j = first_control; j <= last_span; ++j) {
    const std::array indices{control_index(0, j), control_index(1, j), control_index(2, j)};
    for (size_t i = 0; i < weights.size(); ++i) {
      work.visit();
      if (spline.weights[indices[i]] != weights[i]) return TangentMaterialContact::Unproved;
    }
    for (int axis = 0; axis < 2; ++axis) {
      work.visit();
      const int k = projection.axis(axis);
      const std::array poles{spline.poles[indices[0]][k], spline.poles[indices[1]][k],
                             spline.poles[indices[2]][k]};
      auto value = detail::quadratic_bezier_value_slope(poles, ordinate_weights, low, high);
      if (!value) return TangentMaterialContact::Unproved;
      auto &direction = along_fixed[j - first_control][axis];
      if (rational) {
        // Differentiate the quotient with a common positive denominator.
        for (long double term : weight->value) {
          work.visit();
          if (!detail::exact::accumulate_scaled(direction, value->half_slope, term)) {
            return TangentMaterialContact::Unproved;
          }
        }
        for (long double term : weight->half_slope) {
          work.visit();
          if (!detail::exact::accumulate_scaled(direction, value->value, -term)) {
            return TangentMaterialContact::Unproved;
          }
        }
      }
      else {
        direction = std::move(value->half_slope);
      }
      position[j - first_control][axis] = std::move(value->value);
    }
  }
  // The omitted normal component is a positive blend of determinants of
  // these projected derivative control vectors. Common positive derivative
  // scales and the fixed-span width cancel from its sign.
  const int x = projection.axis(0), y = projection.axis(1);
  const auto normal = product_sum_sign({{plane.u[x], plane.v[y]}, {-plane.u[y], plane.v[x]}});
  if (!normal || !*normal) return TangentMaterialContact::Unproved;
  const int expected = -*normal * plane_face.orientation * spline_face.orientation *
                       (fixed == 0 ? 1 : -1);
  std::vector<ProjectedControl> along_varying(count - 1);
  for (size_t j = 0; j + 1 < count; ++j) {
    const size_t index = first_control + j;
    // A zero derivative denominator is a discontinuity between active spans.
    if (transverse_knots[index + degree + 1] <= transverse_knots[index + 1]) {
      return TangentMaterialContact::Unproved;
    }
    along_varying[j] = position[j + 1];
    for (int axis = 0; axis < 2; ++axis) {
      work.visit();
      if (!detail::exact::accumulate_scaled(along_varying[j][axis], position[j][axis], -1)) {
        return TangentMaterialContact::Unproved;
      }
    }
  }
  for (size_t span = first_span; span <= last_span; ++span) {
    work.visit();
    if (transverse_knots[span] == transverse_knots[span + 1]) continue;
    const size_t first = span - degree - first_control, last = span - first_control;
    for (size_t j = first; j < last; ++j) {
      for (size_t i = first; i <= last; ++i) {
        Expansion determinant;
        for (int axis = 0; axis < 2; ++axis) {
          for (long double term : along_fixed[i][axis]) {
            work.visit();
            if (!detail::exact::accumulate_scaled(
                    determinant, along_varying[j][1 - axis], axis == 0 ? term : -term))
            {
              return TangentMaterialContact::Unproved;
            }
          }
        }
        if (expected * determinant.back() <= 0) return TangentMaterialContact::Unproved;
      }
    }
  }
  return *side == plane_face.orientation ? TangentMaterialContact::External :
                                         TangentMaterialContact::Overlapping;
}

bool spline_has_exact_plane_incidence(const RationalBSplineCurve &curve,
                                      const Surface &plane,
                                      ClipWork &work)
{
  for (Vec3 pole : curve.poles) {
    work.visit();
    Curve point;
    point.origin = pole;
    if (detail::exact::line_plane_sign(plane, point, 0) != 0) return false;
  }
  return true;
}

struct TrimBorder {
  Edge edge;
  Curve map;
  Curve spatial;
  const Coedge *original = nullptr;
  bool rounded_plane_projection = false;
};

struct FaceTrim {
  std::vector<TrimBorder> borders;
  UVTrimClassifier classifier;
  std::optional<PlaneProjection> projection;
};
}  // namespace

struct detail::SplineFaceTrimCache {
  struct Key {
    Id face, support;
    double tolerance;
    std::optional<std::array<SurfaceUV, 2>> chart;
    bool allow_rounded_borders;

    auto operator<=>(const Key &) const = default;
  };

  struct Entry {
    const Face *face;
    const Surface *support;
    FaceTrim trim;
  };

  const Model &source;
  std::map<Key, Entry> entries;
  size_t remaining_storage = 65536;
};

namespace {
thread_local detail::SplineFaceTrimCache *active_trim_cache = nullptr;
}  // namespace

detail::ScopedSplineFaceTrims::ScopedSplineFaceTrims(const Model &source)
    : cache_(new SplineFaceTrimCache{source, {}}), previous_(active_trim_cache)
{
  active_trim_cache = cache_.get();
}

detail::ScopedSplineFaceTrims::~ScopedSplineFaceTrims()
{
  active_trim_cache = previous_;
}

namespace {

FaceTrim prepare_trim(const Model &source, const Face &f, const Surface &support,
                      const SurfaceDomain *chart, size_t &edges_left, double tolerance,
                      ClipWork &work, bool allow_rounded_borders = false)
{
  auto *cache = active_trim_cache;
  const bool finite_chart = !chart || (std::isfinite(chart->min[0]) &&
                                      std::isfinite(chart->min[1]) &&
                                      std::isfinite(chart->max[0]) &&
                                      std::isfinite(chart->max[1]));
  const detail::SplineFaceTrimCache::Key key{
      f.id, support.id, tolerance,
      chart ? std::optional(std::array{chart->min, chart->max}) : std::nullopt,
      allow_rounded_borders};
  if (cache && &cache->source == &source && finite_chart && std::isfinite(tolerance)) {
    if (const auto found = cache->entries.find(key); found != cache->entries.end()) {
      const auto &entry = found->second;
      if (entry.face == &f && entry.support == &support) {
        require(edges_left >= entry.trim.borders.size(),
                "Spline face pair exhausted its border budget");
        edges_left -= entry.trim.borders.size();
        return entry.trim;
      }
      cache = nullptr;
    }
  }
  else {
    cache = nullptr;
  }

  FaceTrim result;
  const Curve *profile = support.kind == SurfaceKind::Cone ? curve(source, support.curve) :
                                                            nullptr;
  if (!chart)
    result.projection = plane_projection(support);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Vertex> source_vertices(source.vertices);
  std::vector<UVArc> arcs;
  std::vector<std::vector<UVArcUse>> loops;
  std::map<Id,UVVertex> vertices;
  std::optional<detail::SplineChartBoundary> spline_boundary;
  if (support.kind == SurfaceKind::BSpline) {
    spline_boundary.emplace(source, *support.spline, vertices);
  }
  std::set<Id> used_edges;
  auto add = [&](const std::vector<Coedge> &loop) {
    loops.emplace_back();
    for (const Coedge &use : loop) {
      require(edges_left > 0, "Spline face pair exhausted its border budget");
      --edges_left;
      const Edge &e = *edges.at(use.edge);
      const Curve &spatial = *curves.at(e.curve);
      require(used_edges.insert(e.id).second,"Spline face pair requires separate seam charts");
      Curve map;
      bool rounded_projection = false;
      if (const auto &projection = result.projection) {
        size_t visits = 0;
        const detail::PlanarProjection axes{projection->axis(0), projection->axis(1)};
        const bool exact = detail::project_planar_arc(
            spatial, support, axes, map, visits, work.predicates);
        work.visit(visits);
        if (!exact) {
          const bool spline_border = spatial.kind == CurveKind::BSpline && spatial.spline;
          require(allow_rounded_borders && (spatial.kind == CurveKind::Line || spline_border),
                  "Planar border could not be projected with exact incidence");
          double scale = std::max({1., length(spatial.origin), length(spatial.u),
                                   length(support.origin)});
          if (spline_border) {
            work.visit(spatial.spline->poles.size());
            for (const Vec3 pole : spatial.spline->poles) {
              scale = std::max(scale, length(pole));
            }
          }
          const double roundoff = 128 * std::numeric_limits<double>::epsilon() * scale;
          require(std::isfinite(roundoff) &&
                      planar_parameter_curve(spatial, e, support, std::min(roundoff, tolerance)),
                  "Planar border could not be projected with exact incidence");
          // Keep both original projected coordinates and the native parameter.
          // Any crossing must also be valid on the exact dropped-axis lift.
          map = spatial;
          if (spline_border) {
            work.visit(spatial.spline->poles.size());
            auto projected = std::make_shared<RationalBSplineCurve>(*spatial.spline);
            for (Vec3 &pole : projected->poles) {
              pole = axes.project(pole);
            }
            map.spline = std::move(projected);
          }
          else {
            map.origin = axes.project(spatial.origin);
            map.u = axes.project(spatial.u);
          }
          rounded_projection = true;
        }
      }
      else {
        require(bool(use.parameter_curve), "Spline face pair requires native parameter trims");
        map = *use.parameter_curve;
        require(detail::verify_source_parameter_curve(
                    spatial, map, support, e, tolerance, profile, nullptr),
                "Spline border map exceeds the section tolerance");
        require(detail::spline_trim_in_chart(map,e,*chart),
                "Spline chart does not cover the original face border");
        if (map.kind == CurveKind::BSpline) {
          work.visit();
          if (const auto affine = detail::exact_affine_rim_map(map)) {
            map = *affine;
          }
        }
      }
      auto chart_vertices = e.vertices;
      for (size_t i = 0; i < 2; ++i) {
        const double t = i ? e.end : e.start;
        Vec3 uv = evaluate(map,t);
        if (result.projection) {
          const Vec3 anchor = result.projection->project(source_vertices.at(e.vertices[i])->position);
          require(length(uv - anchor) <= uv_tolerance,
                  "Projected planar trim escaped its source vertex");
          uv = anchor;
        }
        const SurfaceUV position{uv.x,uv.y};
        if (spline_boundary) {
          chart_vertices[i] = spline_boundary->add(e.vertices[i], position);
          continue;
        }
        const auto [it,inserted] = vertices.emplace(e.vertices[i],UVVertex{e.vertices[i],position});
        if (!inserted && it->second.position != position) {
          // Quadric charts already share this original vertex. Independent
          // curve fits can differ by a few rounding bits on the same lift.
          const auto &anchor = it->second.position;
          const double scale = std::max({1., std::abs(anchor[0]), std::abs(anchor[1]),
                                        std::abs(position[0]), std::abs(position[1])});
          const double roundoff = 128 * std::numeric_limits<double>::epsilon() * scale;
          require(detail::regular_quadric_kind(support.kind) &&
                      std::hypot(position[0] - anchor[0], position[1] - anchor[1]) <=
                          std::min(roundoff, uv_tolerance),
                  "Face border UV endpoints differ");
        }
      }
      const Id arc = arcs.size()+1;
      arcs.push_back({arc,map,e.start,e.end,chart_vertices[0],chart_vertices[1]});
      loops.back().push_back({arc,use.reversed});
      result.borders.push_back({e, std::move(map), spatial, &use, rounded_projection});
    }
    if (spline_boundary) {
      const size_t previous = arcs.size();
      spline_boundary->close(arcs, loops.back());
      work.visit(arcs.size() - previous);
    }
  };
  add(f.outer);
  for (const auto &hole : f.holes) {
    add(hole);
  }
  std::vector<UVVertex> points;
  for (const auto &[id,point] : vertices) {
    points.push_back(point);
  }
  std::string message;
  const auto classifier = prepare_uv_trim_classifier(points,arcs,loops,uv_tolerance,&message);
  if (!classifier) {
    throw std::runtime_error(message);
  }
  result.classifier = *classifier;
  if (cache && cache->entries.size() < 4096 && face(source, f.id) == &f &&
      surface(source, support.id) == &support)
  {
    size_t storage = arcs.size();
    if (result.projection) {
      for (const TrimBorder &border : result.borders) {
        if (border.map.spline) {
          storage += border.map.spline->poles.size();
        }
      }
    }
    if (storage <= cache->remaining_storage) {
      cache->entries.emplace(key, detail::SplineFaceTrimCache::Entry{&f, &support, result});
      cache->remaining_storage -= storage;
    }
  }
  return result;
}

struct SectionJoin {
  Vec3 position;
  std::optional<Vec3> chart;
  Id chart_trim_edge = 0;
  bool preserve_spline = false;
  /** The original planar crossing and its stored endpoint lie in this interval. */
  std::optional<std::array<double, 2>> planar_crossing = std::nullopt;
};

struct Crossing {
  double parameter;
  EdgeIntersectionParameter attachment;
  bool tangent = false;
  std::optional<SectionJoin> join = std::nullopt;
  std::optional<Vec3> represented_point = std::nullopt;
  Id chart_corner = 0;
  /** Independently verified parameter of a crossing on the original saved section. */
  std::optional<SplinePlaneRoot> saved_section_root = std::nullopt;
  /** The exact section root and its represented split both lie in this bracket. */
  std::optional<std::array<double, 2>> section_parameter_bracket = std::nullopt;
};

Surface uv_line_plane(const Curve &map)
{
  Surface plane;
  plane.origin = map.origin;
  plane.u = map.u;
  plane.v.z = 1;
  return plane;
}

bool exact_point(const Curve &c, double t, Vec3 p, ClipWork &work)
{
  return detail::exact_curve_point(c, t, p, [&]() { work.visit(); });
}

Id exact_saved_line_endpoint(const Model &source,
                             const Edge &edge,
                             const Curve &line,
                             double parameter,
                             Vec3 position,
                             double tolerance,
                             ClipWork &work)
{
  const Id id = parameter == edge.start ? edge.vertices[0] :
                parameter == edge.end ? edge.vertices[1] : 0;
  if (!id || line.kind != CurveKind::Line || vertex(source, id)->position != position) {
    return 0;
  }
  const bool matches = exact_point(line, parameter, position, work) ||
                       detail::matches_rounded_line_endpoint(line, position, parameter, tolerance);
  return matches ? id : 0;
}

size_t spline_span_at(const RationalBSplineCurve &s, double t)
{
  const auto begin = s.knots.begin() + s.degree;
  const auto end = s.knots.begin() + s.poles.size() + 1;
  const auto knot = t == s.knots[s.poles.size()] ? std::lower_bound(begin, end, t) :
                                                 std::upper_bound(begin, end, t);
  return size_t(knot - s.knots.begin() - 1);
}

std::array<Expansion, 4> exact_spline_position(const RationalBSplineCurve &s,
                                               double t,
                                               ClipWork &work)
{
  return detail::exact_spline_homogeneous(s, spline_span_at(s,t), t, [&]() { work.visit(); });
}

bool curve_interval_near_vertex(const Curve &curve,
                                double lower,
                                double upper,
                                Vec3 stored,
                                double tolerance,
                                ClipWork &work);

std::optional<SurfaceBounds> bound_trim_curve(
    const Curve &curve, double start, double end, ClipWork &work);
bool section_matches_planar_trim(const Curve &section,
                                 const std::array<double, 2> &interval,
                                 const SurfaceBounds &bounds,
                                 const FaceTrim &trim,
                                 double tolerance,
                                 bool inside,
                                 ClipWork &work);

void cut_spline_border(const Model &source, const Surface &support, const TrimBorder &border,
                       const SplinePlaneSectionCurve &section, const Curve &cut,
                       double tolerance, ClipWork &work, std::vector<Crossing> &crossings,
                       const FaceTrim *opposing_trim)
{
  const auto &line = border.map;
  const auto &e = border.edge;
  const Surface cutting = uv_line_plane(cut);
  auto sign = [&](double t) {
    work.visit();
    const auto value = detail::exact::line_plane_sign(cutting, line, t);
    require(bool(value),"Spline border sign exceeded exact arithmetic");
    return *value;
  };
  const int a = sign(e.start), b = sign(e.end);
  if (a != 0 && a == b) {
    return;
  }
  require(a != 0 || b != 0,"Spline section overlaps a spline trim border");
  const auto hit = detail::isolate_line_plane_root(cutting,line,[&]() { work.visit(); });
  require(bool(hit),"Spline trim root could not be isolated");
  const auto inverse_hit = detail::isolate_line_plane_root(uv_line_plane(line), cut,
                                                          [&]() { work.visit(); });
  require(inverse_hit && inverse_hit->lower == inverse_hit->upper &&
              inverse_hit->parameter >= section.interval[0] &&
              inverse_hit->parameter <= section.interval[1],
          "Spline border root needs an exact section parameter inside its chart");
  const double cut_t = inverse_hit->parameter;
  if (hit->lower != hit->upper) {
    const Curve &spatial = border.spatial;
    if (spatial.kind != CurveKind::Line && opposing_trim) {
      // A crossing outside the opposing face cannot bound a retained
      // interval. Exclude it using the support's verified spatial error.
      const auto bounds = bound_trim_curve(section.spatial, cut_t, cut_t, work);
      if (bounds && section_matches_planar_trim(section.spatial, {cut_t, cut_t}, *bounds,
                                               *opposing_trim, tolerance, /*inside=*/false, work))
      {
        return;
      }
    }
    require(spatial.kind == CurveKind::Line,
            "Rounded spline trim attachments require a native straight edge");
    int axis = 0;
    for (int i = 1; i < 3; ++i) {
      if (std::abs(spatial.u[i]) > std::abs(spatial.u[axis]))
        axis = i;
    }
    const int uv_axis = std::abs(line.u.x) >= std::abs(line.u.y) ? 0 : 1;
    const Vec3 uv = evaluate(cut, cut_t);
    require(exact_point(cut, cut_t, uv, work), "Spline section UV join is not exactly representable");
    // The stored double must evaluate to the identical UV join for face rebuilding.
    for (double parameter : {hit->lower, hit->upper}) {
      work.visit();
      if (evaluate(line, parameter) != uv ||
          detail::rounded_line_point_parameter(line,e,uv,uv_tolerance) != parameter)
      {
        continue;
      }
      const Vec3 point = evaluate(section.spatial,cut_t);
      // Different exact roots can round to the same double. Compare the
      // original UV and spatial parameter ratios before joining the curves.
      const auto same_parameter = product_sum_sign({
          {point[axis],line.u[uv_axis]}, {-spatial.origin[axis],line.u[uv_axis]},
          {-uv[uv_axis],spatial.u[axis]}, {line.origin[uv_axis],spatial.u[axis]}});
      if (same_parameter == 0 &&
          detail::rounded_line_point_parameter(spatial,e,point,tolerance) == parameter &&
          exact_point(section.spatial,cut_t,point,work))
      {
        crossings.push_back({cut_t,{e.id,parameter,true}});
        return;
      }
    }
    if (support.kind == SurfaceKind::BSpline && section.spline_uv_error == 0) {
      const int varying = line.u.x == 0 ? 1 : 0, fixed = 1 - varying;
      const auto &spline = *support.spline;
      const std::array knots{&spline.u_knots, &spline.v_knots};
      const std::array degrees{spline.u_degree, spline.v_degree};
      const std::array sizes{spline.u_count, spline.v_count};
      const auto &along = *knots[varying];
      const auto &across = *knots[fixed];
      const Vec3 first = evaluate(line, e.start), last = evaluate(line, e.end);
      // A complete straight ruling can have an independently rounded chart
      // origin and extent. Its spatial line must be exactly the original
      // vertex-to-vertex parameterization before reanchoring any chart cut.
      const bool complete_ruling = degrees[varying] == 1 && sizes[varying] == 2 &&
                                   line.u[fixed] == 0 &&
                                   (line.origin[fixed] == across[degrees[fixed]] ||
                                    line.origin[fixed] == across[sizes[fixed]]) &&
                                   std::min(first[varying], last[varying]) == along[1] &&
                                   std::max(first[varying], last[varying]) == along[2];
      const auto visit = [&]() { work.visit(); };
      const auto point = complete_ruling &&
                                 exact_point(spatial, e.start,
                                             vertex(source, e.vertices[0])->position, work) &&
                                 exact_point(spatial, e.end,
                                             vertex(source, e.vertices[1])->position, work) ?
                             detail::exact_spline_chart_point(spline, uv, visit) :
                             std::nullopt;
      const auto contact = point ?
                               detail::interior_line_spline_contact(
                                   spatial, e, *point, tolerance, visit) :
                               std::nullopt;
      if (contact) {
        const double parameter = contact->parameter;
        const Vec3 rim_uv = evaluate(line, parameter);
        const double rounding = 64 * std::numeric_limits<double>::epsilon() *
                                std::max({1., length(uv), length(rim_uv)});
        const double lo = std::min(hit->lower, parameter);
        const double hi = std::max(hit->upper, parameter);
        if (detail::rounded_line_point_parameter(spatial, e, contact->position, tolerance) ==
                parameter &&
            length(rim_uv - uv) <= rounding &&
            curve_interval_near_vertex(spatial, lo, hi, contact->position, tolerance / 16, work) &&
            curve_interval_near_vertex(
                section.spatial, cut_t, cut_t, contact->position, tolerance / 16, work))
        {
          crossings.push_back({cut_t,
                               {e.id, parameter, true},
                               false,
                               SectionJoin{contact->position, rim_uv, e.id}});
          return;
        }
      }
    }
    throw std::runtime_error("Spline trim root needs a proved rounded line attachment");
  }
  const double t = hit->parameter;
  require(t >= std::min(e.start,e.end) && t <= std::max(e.start,e.end),
          "Spline border root is outside its native trim");
  if (a != 0 && b != 0) {
    crossings.push_back({cut_t,{e.id,t}});
    return;
  }
  const double endpoint = a == 0 ? e.start : e.end;
  const Id vertex_id = a == 0 ? e.vertices[0] : e.vertices[1];
  const Vec3 position = vertex(source,vertex_id)->position;
  require(t == endpoint, "Spline section corner left its original trim endpoint");
  bool corner = exact_point(border.spatial, endpoint, position, work) &&
                exact_point(section.spatial, cut_t, position, work);
  if (!corner && support.kind == SurfaceKind::BSpline && section.spline_uv_error == 0) {
    // The two exact chart lines can meet at a saved corner even when either
    // derived spatial curve rounded its controls. Recover the corner from the
    // common support and verify both stored evaluations against it.
    const Vec3 uv = evaluate(cut, cut_t);
    if (exact_point(cut, cut_t, uv, work) && exact_point(line, endpoint, uv, work)) {
      const auto point = detail::exact_spline_chart_point(
          *support.spline, uv, [&]() { work.visit(); });
      corner = bool(point);
      for (int axis = 0; axis < 3 && corner; ++axis) {
        corner = detail::exact::rounded_ratio((*point)[axis], (*point)[3]) == position[axis];
      }
      corner = corner &&
               curve_interval_near_vertex(border.spatial, endpoint, endpoint, position, tolerance, work) &&
               curve_interval_near_vertex(section.spatial, cut_t, cut_t, position, tolerance, work);
    }
  }
  require(corner, "Spline section corner is not the exact shared trim vertex");
  Crossing corner_hit{cut_t, {e.id, endpoint}};
  corner_hit.represented_point = position;
  corner_hit.chart_corner = vertex_id;
  crossings.push_back(std::move(corner_hit));
}

bool disjoint_bounds(const SurfaceBounds &a, const SurfaceBounds &b, double tolerance);

/** Use the original tensor-product section to find every root against a
 * straight rim. A rounded Cartesian isocurve can move these roots. */
SplinePlaneIntersection exact_isoline_border_roots(const RationalBSplineSurface &surface,
                                                   const Curve &map,
                                                   const Edge &interval,
                                                   const Surface &plane,
                                                   ClipWork &work,
                                                   bool allow_affine_rounding = false)
{
  const int varying = map.u.x == 1 ? 0 : 1, fixed = 1 - varying;
  require(map.u[varying] == 1 && map.u[fixed] == 0 && map.origin[varying] == 0,
          "Expected the original affine isoparametric map");
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(plane, visit);
  const auto &knots = varying == 0 ? surface.u_knots : surface.v_knots;
  const auto first = std::upper_bound(knots.begin(), knots.end(), interval.start);
  const auto last = std::lower_bound(first, knots.end(), interval.end);
  work.visit(last - first);
  std::vector<double> breaks{interval.start};
  breaks.insert(breaks.end(), first, last);
  breaks.push_back(interval.end);
  breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());
  const auto bernstein = [&](double low, double high) {
    const auto controls = detail::exact_isoline_span_controls(
        surface, varying, map.origin[fixed], low, high, visit);
    require(bool(controls), "Could not extract original isoline span");
    std::vector<detail::ExactSplineCoefficient> result;
    result.reserve(controls->size());
    for (const auto &control : *controls) {
      // Both active knot spans contribute the same positive scale.
      result.push_back({height(control), {1}});
    }
    return result;
  };
  const auto is_root = [&](double t) {
    const auto point = detail::exact_spline_chart_point(surface, evaluate(map, t), visit);
    require(bool(point), "Plane rim sample left the original isoline");
    return height(*point).back() == 0;
  };
  return detail::isolate_exact_spline_roots(
      breaks, bernstein, is_root, {0, work.visits, work.coefficients},
      work.charge_root_work ? &work.predicates : nullptr, allow_affine_rounding);
}

struct SectionChartBounds {
  const Curve &map;
  const SurfaceBounds &bounds;
  const Surface *isoline_support = nullptr;
  bool clip_original_isoline = false;
};

struct RoundedSectionChart {
  const SplinePlaneIsoline &isoline;
  const Surface &support, &plane;
  const Curve &map;
};

bool section_preserves_sweep_coordinate(const RoundedSectionChart &chart,
                                        const RationalBSplineCurve &section,
                                        const Curve &line,
                                        const PlaneProjection projection,
                                        ClipWork &work)
{
  if (chart.isoline.fixed_axis != 0 || chart.map.kind != CurveKind::Line ||
      chart.map.origin.y != 0 || chart.map.u != Vec3{0, 1, 0} || section.degree != 1 ||
      section.poles.size() != 2 || section.weights[0] != section.weights[1] ||
      section.knots[0] != section.knots[1] || section.knots[2] != section.knots[3])
  {
    return false;
  }
  const auto sweep = detail::axis_aligned_spline_sweep(chart.support);
  if (!sweep || projection.omitted == sweep->world_axis || line.u[sweep->world_axis] != 0) {
    return false;
  }
  // The lifted trim fixes the sweep coordinate. The section and the original surface must
  // reach that coordinate at the same parameter, even when the profile parameter rounded.
  const auto [begin, end] = sweep->interval;
  for (int i = 0; i < 2; ++i) {
    work.visit();
    const double t = section.knots[i + 1];
    if (product_sum_sign({{section.poles[i][sweep->world_axis]}, {-begin}, {-end, t}, {begin, t}}) != 0) {
      return false;
    }
  }
  return true;
}

/** A stored affine section on a variable-width ruling may round differently
 * from its original chart. Check that the original isoline crosses the same
 * finite line within the error bound of the certified stored contact. */
bool variable_ruling_preserves_contact(const RoundedSectionChart &chart,
                                       const Curve &line,
                                       const Edge &edge,
                                       const Edge &section,
                                       const Surface &fence,
                                       double t,
                                       Vec3 position,
                                       double tolerance,
                                       ClipWork &work)
{
  if (chart.isoline.fixed_axis != 0 || chart.map.kind != CurveKind::Line ||
      chart.map.origin.y != 0 || chart.map.u != Vec3{0, 1, 0} ||
      !detail::axis_aligned_spline_ruling(chart.support))
  {
    return false;
  }
  const auto &spline = *chart.support.spline;
  const auto &root = chart.isoline.root;
  const double margin = 256 * std::numeric_limits<double>::epsilon() *
                        std::max(1., std::abs(t));
  const double lower = t - margin, upper = t + margin;
  if (!(section.start < lower && upper < section.end)) {
    return false;
  }
  const auto bounds = [&](double first, double last) {
    work.visit(spline.poles.size());
    return bound_surface(spline, {{root.lower, first}, {root.upper, last}});
  };
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(fence, visit);
  const auto fence_side = [&](double v) -> int {
    const auto controls = detail::exact_isoline_span_controls(
        spline, 0, v, root.lower, root.upper, visit);
    if (!controls) {
      return 0;
    }
    int sign = 0;
    for (const auto &control : *controls) {
      const long double value = height(control).back();
      const int side = (value > 0) - (value < 0);
      if (!side || (sign && sign != side)) {
        return 0;
      }
      sign = side;
    }
    return sign;
  };
  const int before = fence_side(lower), after = fence_side(upper);
  if (!before || before != -after) {
    return false;
  }
  const auto crossing = bounds(lower, upper);
  if (!crossing) {
    return false;
  }
  int axis = 0;
  for (int i = 0; i < 3; ++i) {
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) {
      axis = i;
    }
    if (std::max((long double)position[i] - crossing->min[i],
                 (long double)crossing->max[i] - position[i]) > tolerance / 64.L)
    {
      return false;
    }
  }
  const auto [start, finish] = std::minmax(edge.start, edge.end);
  const int direction = line.u[axis] > 0 ? 1 : -1;
  const double first = direction > 0 ? crossing->min[axis] : crossing->max[axis];
  const double last = direction > 0 ? crossing->max[axis] : crossing->min[axis];
  work.visit(2);
  return detail::exact::product_sum_sign(
             {{first}, {-line.origin[axis]}, {-line.u[axis], start}}) == direction &&
         detail::exact::product_sum_sign(
             {{last}, {-line.origin[axis]}, {-line.u[axis], finish}}) == -direction;
}

void cut_plane_border(const Edge &e, const Curve &line, const Curve &section, const Edge &interval,
                      PlaneProjection projection, double tolerance, ClipWork &work,
                      std::vector<Crossing> &crossings, bool allow_rounded = true,
                      bool allow_rounded_section = false,
                      const SectionChartBounds *chart = nullptr,
                      const RoundedSectionChart *rounded_chart = nullptr,
                      const Model *source = nullptr)
{
  // Lift the projected border into a plane through its original spatial line.
  // Since the projection is injective on the source face, this plane meets
  // the face only along the border's carrier.
  Surface cutting;
  cutting.origin = line.origin;
  cutting.u = line.u;
  cutting.v[projection.omitted] = 1;
  const auto query = [&](bool nearest) {
    require(work.visits && work.coefficients,"Spline face pair exhausted border root work");
    const size_t visits = work.charge_root_work ? std::min(work.visits, size_t(1048576)) :
                                                   work.visits;
    auto roots = detail::intersect_spline_plane_with_work(
        section, interval, cutting, {nearest ? tolerance : 0, visits, work.coefficients, nearest},
        work.charge_root_work ? &work.predicates : nullptr);
    work.visits -= roots.visited;
    work.coefficients -= roots.coefficient_updates;
    return roots;
  };
  bool original_roots = chart && chart->clip_original_isoline;
  const auto from_original = [&]() {
    auto result = exact_isoline_border_roots(
        *chart->isoline_support->spline, chart->map, interval, cutting, work,
        allow_rounded_section);
    work.visits -= result.visited;
    work.coefficients -= result.coefficient_updates;
    return result;
  };
  auto roots = original_roots ? from_original() : query(false);
  if (!original_roots && chart && chart->isoline_support && allow_rounded_section &&
      roots.status == SplinePlaneStatus::Unresolved && work.visits && work.coefficients)
  {
    // Even on the correct plane, rounding the isocurve controls can move
    // the intersection with a straight rim off its exact chart parameter.
    auto authored = from_original();
    if (authored.status == SplinePlaneStatus::Complete) {
      roots = std::move(authored);
      original_roots = true;
    }
  }
  if (!original_roots && allow_rounded_section && roots.status == SplinePlaneStatus::Unresolved &&
      work.visits && work.coefficients)
  {
    roots = query(true);
  }
  if (roots.status != SplinePlaneStatus::Complete) {
    throw std::runtime_error("Plane trim root: "+roots.message);
  }
  require(roots.intersection.state != EdgePlaneState::Coincident,
          "Spline section overlaps a planar border line");
  const int x = projection.axis(0), y = projection.axis(1);
  const int axis = std::abs(line.u[x]) >= std::abs(line.u[y]) ? x : y;
  const int direction = line.u[axis] > 0 ? 1 : -1;
  const auto &s = *section.spline;
  for (const auto &root : roots.roots) {
    if (chart) {
      // The section can extend past its trimmed face. A complete root
      // bracket outside that face cannot contribute a rim crossing.
      const auto box = bound_trim_curve(chart->map, root.lower, root.upper, work);
      if (box && disjoint_bounds(*box, chart->bounds, uv_tolerance)) continue;
    }
    const double t = root.parameter;
    const auto visit = [&]() { work.visit(); };
    const Vec3 uv = chart ? evaluate(chart->map, t) : Vec3{};
    std::optional<RoundedIsolineRoot> isoline_root;
    std::optional<detail::ExactHomogeneousPoint> original;
    if (chart && chart->isoline_support && exact_point(chart->map, t, uv, work)) {
      if (root.lower == root.upper) {
        original = detail::exact_spline_chart_point(*chart->isoline_support->spline, uv, visit);
      }
      else if (original_roots) {
        const int varying = chart->map.u.x == 1 ? 0 : 1;
        original = detail::exact_affine_isoline_point(
            *chart->isoline_support->spline, uv[1 - varying], varying, root.lower, root.upper, t,
            cutting, visit);
        isoline_root = RoundedIsolineRoot{root.lower, root.upper, varying, projection.omitted};
      }
    }
    require(!original_roots || (original && !root.tangent),
            "A rounded isocurve needs an exact transverse wall crossing");
    const auto h = original_roots ? *original : exact_spline_position(s, t, work);
    const auto record_contact = [&](const detail::LineSplineContact &contact, Id support, Vec3 uv) {
      EdgeIntersectionParameter attachment{e.id, contact.parameter, true};
      attachment.rounded_line_spline = RoundedLineSplinePoint{section.spline, t, support, uv, isoline_root};
      crossings.push_back({t, std::move(attachment), false, std::nullopt, contact.position});
    };
    if (rounded_chart && root.lower == root.upper && !root.tangent) {
      // An exact parameter on the stored section fixes the other chart
      // coordinate. Recover the actual point before the fixed chart root
      // rounded, then check it against this native finite line.
      const auto &isoline = rounded_chart->isoline;
      const auto &fixed_root = isoline.root;
      const int fixed = isoline.fixed_axis;
      const auto point = detail::exact_affine_isoline_point(
          *rounded_chart->support.spline, t, fixed, fixed_root.lower, fixed_root.upper,
          fixed_root.parameter, rounded_chart->plane, visit);
      const auto contact = point ?
          detail::interior_line_spline_contact(line, e, *point, tolerance, visit) : std::nullopt;
      if (contact && curve_interval_near_vertex(section, t, t, contact->position, tolerance, work)) {
        Vec3 location{};
        location[fixed] = fixed_root.parameter;
        location[1 - fixed] = t;
        isoline_root = RoundedIsolineRoot{fixed_root.lower, fixed_root.upper, fixed,
                                         projection.omitted, rounded_chart->plane.id};
        record_contact(*contact, rounded_chart->support.id, location);
        continue;
      }
    }
    if (root.lower != root.upper && !isoline_root) {
      require(allow_rounded_section && !root.tangent && interval.start < root.lower &&
                  root.upper < interval.end &&
                  std::nextafter(root.lower, INFINITY) == root.upper,
              "Plane trim root needs an isolated interior section crossing");
      const bool variable_ruling = rounded_chart && section.spline->degree == 1 &&
          detail::axis_aligned_spline_ruling(rounded_chart->support).has_value();
      const bool preserves_coordinate = (chart && !chart->isoline_support) ||
          (rounded_chart && section_preserves_sweep_coordinate(
                                *rounded_chart, *section.spline, line, projection, work));
      if (preserves_coordinate || variable_ruling)
      {
        const auto exact = detail::exact_affine_curve_plane_point(
            *section.spline, root.lower, root.upper, t, cutting, visit);
        const auto contact = exact ?
                                 detail::interior_line_spline_contact(line, e, *exact, tolerance, visit) :
                                 std::nullopt;
        if (contact &&
            curve_interval_near_vertex(section, root.lower, root.upper, contact->position,
                                       tolerance / 16, work) &&
            (preserves_coordinate ||
             variable_ruling_preserves_contact(
                 *rounded_chart, line, e, interval, cutting, t, contact->position, tolerance, work)))
        {
          isoline_root = RoundedIsolineRoot{root.lower, root.upper, 0, projection.omitted, 0,
                                           RoundedLineRootSource::SectionCurve};
          record_contact(*contact, 0, {});
          continue;
        }
      }
      const auto box = bound_trim_curve(section, root.lower, root.upper, work);
      require(bool(box), "Could not bound the rounded plane trim crossing");
      const auto limits = std::minmax(e.start, e.end);
      const double start = direction > 0 ? limits.first : limits.second;
      const double end = direction > 0 ? limits.second : limits.first;
      const auto compare = [&](double position, double parameter) {
        work.visit();
        return product_sum_sign({{position}, {-line.origin[axis]}, {-line.u[axis], parameter}});
      };
      if (compare(box->max[axis], start) == -1 || compare(box->min[axis], end) == 1) continue;
      require(compare(box->min[axis], start) == 1 && compare(box->max[axis], end) == -1,
              "Rounded section crossing could reach an original trim corner");
      const Vec3 point = evaluate(section, t);
      for (int coord = 0; coord < 3; ++coord) {
        work.visit();
        require(detail::exact::rounded_ratio(h[coord], h[3]) == point[coord] &&
                    std::max((long double)point[coord] - box->min[coord],
                             (long double)box->max[coord] - point[coord]) <=
                        (long double)tolerance / 16,
                "Rounded section crossing lacks a close represented point");
      }
      const auto visit = [&]() { work.visit(); };
      const auto native = detail::exact_straight_edge_parameter(line, e, point, visit);
      if (native) {
        require(limits.first < *native && *native < limits.second,
                "Rounded section crossing met a stored trim endpoint");
        crossings.push_back({t, {e.id, *native}});
        continue;
      }
      work.visit();
      const auto rounded = detail::rounded_line_point_parameter(line, e, point, tolerance);
      require(bool(rounded), "Rounded section crossing needs a proved native line point");
      crossings.push_back({t, {e.id, *rounded, true}});
      continue;
    }
    if (source && root.lower == root.upper && !original_roots) {
      // A previously split line can store its exact Cartesian corner with
      // a rounded parameter. Prove the native vertex before comparing with
      // the rounded interval bounds.
      const Vec3 position = evaluate(section, t);
      bool at_corner = false;
      for (const double parameter : {e.start, e.end}) {
        const Id id = exact_saved_line_endpoint(*source, e, line, parameter, position, tolerance, work);
        if (id && exact_point(section, t, position, work)) {
          crossings.push_back({t, {e.id, parameter}, root.tangent, std::nullopt, position, id});
          at_corner = true;
          break;
        }
      }
      if (at_corner) {
        continue;
      }
    }
    auto compare = [&](int coord,double native_t) {
      work.visit();
      Expansion residual = h[coord];
      Expansion slope;
      require(detail::exact::accumulate_scaled(residual,h[3],-line.origin[coord]) &&
                  detail::exact::accumulate_scaled(slope,h[3],line.u[coord]) &&
                  detail::exact::accumulate_scaled(residual,slope,-native_t),
              "Planar border attachment exceeded exact arithmetic");
      return residual.back() > 0 ? 1 : residual.back() < 0 ? -1 : 0;
    };
    const int low = direction*compare(axis,std::min(e.start,e.end));
    const int high = direction*compare(axis,std::max(e.start,e.end));
    if (low < 0 || high > 0) {
      continue;
    }
    const Vec3 point = evaluate(section,t);
    if (isoline_root) {
      require(interval.start < root.lower && root.upper < interval.end && low > 0 && high < 0,
              "Rounded original isoline crossing could meet a trim endpoint");
      const auto contact = detail::interior_line_spline_contact(line, e, h, tolerance, visit);
      require(contact && curve_interval_near_vertex(
                  section, root.lower, root.upper, contact->position, tolerance, work),
              "Rounded original isoline lacks a bounded native line contact");
      record_contact(*contact, chart->isoline_support->id, uv);
      continue;
    }
    if (low == 0 || high == 0) {
      const std::array endpoint_parameters{e.start,e.end};
      auto native = std::find_if(endpoint_parameters.begin(),endpoint_parameters.end(),
          [&](double p) { return compare(axis,p) == 0; });
      require(native != endpoint_parameters.end() && exact_point(section,t,point,work) &&
                  exact_point(line,*native,point,work),
              "Spline section meets a planar trim corner without an exact shared point");
      crossings.push_back({t,{e.id,*native},root.tangent});
      continue;
    }
    if (original && !root.tangent) {
      const auto contact = detail::interior_line_spline_contact(line, e, *original, tolerance, visit);
      require(!original_roots || bool(contact), "Original isoline missed its native wall edge");
      if (contact) {
        // An isocurve can have rounded Cartesian controls even at an exact
        // chart parameter. Preserve the original support's exact contact.
        bool exact_position = exact_point(section, t, contact->position, work);
        for (int i = 0; i < 3 && exact_position; ++i) {
          work.visit();
          Expansion residual = (*original)[i];
          require(detail::exact::accumulate_scaled(residual, (*original)[3], -contact->position[i]),
                  "Original trim contact exceeded exact arithmetic");
          exact_position = residual.back() == 0;
        }
        if (!exact_position) {
          record_contact(*contact, chart->isoline_support->id, uv);
          continue;
        }
      }
    }
    // A proved tangent is a trim stop. The adjacent intervals are still
    // classified independently against both faces.
    if (root.tangent) {
      require(exact_point(section, t, point, work),
              "Spline tangent trim contact needs an exact spatial point");
    }
    const double estimate = (point[axis]-line.origin[axis])/line.u[axis];
    const std::array candidates{estimate,std::nextafter(estimate,-INFINITY),
                                std::nextafter(estimate,INFINITY)};
    auto native = std::find_if(candidates.begin(),candidates.end(),[&](double p) {
      return p > std::min(e.start,e.end) && p < std::max(e.start,e.end) &&
             compare(0,p) == 0 && compare(1,p) == 0 && compare(2,p) == 0;
    });
    if (native != candidates.end()) {
      crossings.push_back({t,{e.id,*native},root.tangent});
      continue;
    }
    require(allow_rounded, "Curved UV section needs an exact native border parameter");
    if (root.tangent || exact_point(section,t,point,work)) {
      work.visit();
      const auto rounded = detail::rounded_line_point_parameter(line,e,point,tolerance);
      require(bool(rounded),"Plane trim root lacks a bounded native border parameter");
      crossings.push_back({t,{e.id,*rounded,true},root.tangent});
      continue;
    }
    const auto contact = detail::interior_line_spline_contact(line, e, h, tolerance, visit);
    require(bool(contact), "Rounded plane trim parameter needs a proved spline-line contact");
    record_contact(*contact, 0, {});
  }
}

/** Resolve a Line and a spline in the face chart, retaining each curve's
 * original trim parameter regardless of which curve is first. */
std::vector<std::array<double, 2>> spline_line_chart_crossings(
    const Curve &first,
    const Edge &first_interval,
    const Curve &second,
    const Edge &second_interval,
    ClipWork &work,
    bool verify_endpoint_tangents = false)
{
  const bool first_is_spline = first.kind == CurveKind::BSpline;
  require(first_is_spline ? second.kind == CurveKind::Line :
                             (first.kind == CurveKind::Line && second.kind == CurveKind::BSpline),
          "Spline face clipping needs native line or spline maps");
  const Curve &line = first_is_spline ? second : first;
  const Curve &spline = first_is_spline ? first : second;
  const Edge &line_interval = first_is_spline ? second_interval : first_interval;
  const Edge &spline_interval = first_is_spline ? first_interval : second_interval;
  std::vector<Crossing> found;
  cut_plane_border(line_interval, line, spline, spline_interval, {2}, uv_tolerance, work, found,
                   /*allow_rounded=*/false);
  std::vector<std::array<double, 2>> result;
  result.reserve(found.size());
  for (const auto &hit : found) {
    if (verify_endpoint_tangents && hit.tangent &&
        (hit.attachment.parameter == line_interval.start ||
         hit.attachment.parameter == line_interval.end))
    {
      work.visit();
      require(bool(detail::native_endpoint_jet(spline, hit.parameter, 1)),
              "Spline junction could not prove an exact quadratic tangent");
    }
    const std::array parameters{hit.parameter, hit.attachment.parameter};
    result.push_back(first_is_spline ? parameters : std::array{parameters[1], parameters[0]});
  }
  return result;
}

struct RoundedGraphCrossings {
  double tolerance;
  std::vector<SplinePlaneRoot> roots;
};

// Each pair gives the two original curve parameters of one exact contact.
// A rounded planar query can also request brackets in the shared native parameter.
std::optional<std::vector<std::array<double, 2>>> spline_graph_crossings(
    const Curve &first,
    const Edge &first_interval,
    const Curve &second,
    const Edge &second_interval,
    PlaneProjection projection,
    ClipWork &work,
    bool report_single_endpoint = false,
    RoundedGraphCrossings *rounded = nullptr);

bool spline_trims_clear(const Curve &a, const Edge &a_edge,
                        const Curve &b, const Edge &b_edge,
                        double tolerance, ClipWork &work);

void append_spline_trim_crossing(const Model &source,
                                 const Curve &section,
                                 const TrimBorder &border,
                                 double cut_t,
                                 double border_t,
                                 ClipWork &work,
                                 std::vector<Crossing> &hits)
{
  const Vec3 point = evaluate(section, cut_t);
  require(exact_point(section, cut_t, point, work) &&
              exact_point(border.spatial, border_t, point, work),
          "Spline border crossing needs an exact shared spatial point");
  for (int end = 0; end < 2; ++end) {
    if (border_t == (end == 0 ? border.edge.start : border.edge.end)) {
      work.visit();
      require(vertex(source, border.edge.vertices[end])->position == point,
              "Spline border crossing disagrees with its original trim vertex");
    }
  }
  hits.push_back({cut_t, {border.edge.id, border_t}});
}

bool cut_saved_translated_border(const Model &source,
                                 const Surface &support,
                                 const Surface &cutter,
                                 const TrimBorder &border,
                                 const SplinePlaneSectionCurve &section,
                                 const Edge &interval,
                                 const SplinePlaneIsoline *isoline,
                                 double tolerance,
                                 ClipWork &work,
                                 std::vector<Crossing> &hits);

void cut_spline_chart_border(const Model &source,
                             const Surface &support,
                             const Surface *cutter,
                             const SplinePlaneIsoline *isoline,
                             const TrimBorder &border,
                             const SplinePlaneSectionCurve &section,
                             const Curve &map,
                             const Edge &interval,
                             double tolerance,
                             ClipWork &work,
                             std::vector<Crossing> &hits,
                             const FaceTrim *opposing_trim)
{
  if (map.kind == CurveKind::Line && border.map.kind == CurveKind::Line) {
    cut_spline_border(source, support, border, section, map, tolerance, work, hits, opposing_trim);
    return;
  }
  if (cutter && cut_saved_translated_border(
                    source, support, *cutter, border, section, interval, isoline,
                    tolerance, work, hits))
  {
    return;
  }
  if (map.kind == CurveKind::BSpline && border.map.kind == CurveKind::BSpline) {
    const auto roots = spline_graph_crossings(map, interval, border.map, border.edge, {2}, work);
    if (!roots) {
      require(spline_trims_clear(map, interval, border.map, border.edge, uv_tolerance, work),
              "Curved UV trims need a proved common coordinate or separation");
      return;
    }
    for (const auto &[cut_t, border_t] : *roots) {
      const Vec3 uv = evaluate(map, cut_t);
      require(exact_point(map, cut_t, uv, work) && exact_point(border.map, border_t, uv, work),
              "Curved UV crossing needs an exact shared chart point");
      append_spline_trim_crossing(source, section.spatial, border, cut_t, border_t, work, hits);
    }
    return;
  }
  for (const auto &[cut_t, border_t] :
       spline_line_chart_crossings(map, interval, border.map, border.edge, work))
  {
    const Vec3 point = evaluate(section.spatial, cut_t);
    if (exact_point(section.spatial, cut_t, point, work) &&
        exact_point(border.spatial, border_t, point, work))
    {
      hits.push_back({cut_t, {border.edge.id, border_t}});
      continue;
    }
    if (border.spatial.kind == CurveKind::Line &&
        exact_point(section.spatial, cut_t, point, work))
    {
      if (const Id vertex = exact_saved_line_endpoint(
              source, border.edge, border.spatial, border_t, point, tolerance, work))
      {
        hits.push_back({cut_t, {border.edge.id, border_t}, false, std::nullopt, point, vertex});
        continue;
      }
      const auto hit = detail::exact_line_point_parameter(
          border.spatial, border.edge, point, tolerance);
      if (hit) {
        hits.push_back(
            {cut_t, {border.edge.id, hit->parameter, hit->rounded}, false, std::nullopt, point});
        continue;
      }
    }
    // A certified saved junction can be exact in the old edge and its UV
    // map while the new isocurve's floating controls miss that endpoint.
    const Vec3 anchor = evaluate(border.spatial, border_t);
    const Vec3 uv = evaluate(border.map, border_t);
    Curve probe;
    probe.origin = anchor;
    require(cutter && isoline && isoline->root.lower == isoline->root.upper &&
                map.kind == CurveKind::Line && border.map.spline && border.spatial.spline &&
                border_t != border.edge.start && border_t != border.edge.end &&
                exact_point(map, cut_t, uv, work) && exact_point(border.map, border_t, uv, work) &&
                exact_point(border.spatial, border_t, anchor, work) &&
                detail::exact::line_plane_sign(*cutter, probe, 0) == 0 &&
                curve_interval_near_vertex(
                    section.spatial, cut_t, cut_t, anchor, tolerance / 4, work),
            "Curved UV attachment needs an exact shared spatial point");
    hits.push_back({cut_t, {border.edge.id, border_t}, false,
                    SectionJoin{anchor, std::nullopt, 0, true}});
  }
}

/** A rounded chart knot can shift a UV crossing. Check the complete set of
 * roots against the original spatial border before using the UV intervals. */
void verify_rounded_section_border(const TrimBorder &border,
                                   const Surface &plane,
                                   std::span<const Crossing> hits,
                                   ClipWork &work)
{
  const Curve &curve = border.spatial;
  const Edge &edge = border.edge;
  std::vector<double> parameters;
  if (curve.kind == CurveKind::BSpline) {
    require(work.visits && work.coefficients, "Rounded section border proof exhausted spline work");
    const auto roots = detail::intersect_spline_plane_with_work(
        curve, edge, plane, {0, work.visits, work.coefficients}, &work.predicates);
    work.visits -= roots.visited;
    work.coefficients -= roots.coefficient_updates;
    require(roots.status == SplinePlaneStatus::Complete &&
                roots.intersection.state != EdgePlaneState::Coincident,
            "Rounded section needs complete spatial border roots");
    for (const auto &root : roots.roots) {
      require(!root.tangent && root.lower == root.upper,
              "Rounded section needs exact transverse border roots");
      parameters.push_back(root.parameter);
    }
  }
  else {
    require(curve.kind == CurveKind::Line,
            "Rounded section border proof requires a Line or B-spline edge");
    work.visit(2);
    const auto start = detail::exact::line_plane_sign(plane, curve, edge.start);
    const auto end = detail::exact::line_plane_sign(plane, curve, edge.end);
    require(start && end && (*start || *end), "Rounded section needs a noncoincident border");
    if (*start == 0) parameters.push_back(edge.start);
    else if (*end == 0) parameters.push_back(edge.end);
    else if (*start != *end) {
      const auto root = detail::isolate_line_plane_root(plane, curve, [&]() { work.visit(); });
      require(root && root->lower == root->upper,
              "Rounded section needs an exact Line border root");
      parameters.push_back(root->parameter);
    }
  }
  require(hits.size() == parameters.size(), "Rounded section changed the number of trim crossings");
  std::sort(parameters.begin(), parameters.end());
  std::vector<double> mapped;
  for (const auto &hit : hits) {
    work.visit();
    require(hit.attachment.edge == edge.id && !hit.tangent,
            "Rounded section lost its original border incidence");
    mapped.push_back(hit.attachment.parameter);
  }
  std::sort(mapped.begin(), mapped.end());
  require(mapped == parameters, "Rounded section changed an original trim crossing");
}

double end_parameter(const Edge &edge, int end)
{
  return end == 0 ? edge.start : edge.end;
}

bool line_maps_clear(const TrimBorder &a, const TrimBorder &b, ClipWork &work)
{
  auto separated_by = [&](const TrimBorder &first, const TrimBorder &other) {
    const Surface plane = uv_line_plane(first.map);
    const auto low = detail::exact::line_plane_sign(plane, other.map, other.edge.start);
    const auto high = detail::exact::line_plane_sign(plane, other.map, other.edge.end);
    work.visit();
    require(low && high, "Spline chart cut orientation exceeded exact arithmetic");
    if (*low && *high)
      return *low == *high;
    if (!*low && !*high)
      return false;
    const int contact = *low ? 1 : 0;
    for (int i = 0; i < 2; ++i) {
      if (first.edge.vertices[i] != other.edge.vertices[contact])
        continue;
      bool exact = true;
      for (int axis = 0; axis < 2; ++axis) {
        work.visit();
        const auto difference = product_sum_sign({{first.map.origin[axis]},
            {first.map.u[axis],end_parameter(first.edge,i)},{-other.map.origin[axis]},
            {-other.map.u[axis],end_parameter(other.edge,contact)}});
        exact &= difference && *difference == 0;
      }
      if (exact)
        return true;
    }
    return false;
  };
  if (separated_by(a, b) || separated_by(b, a)) {
    return true;
  }
  // The chart lines have at most one intersection. Verify it rounds to
  // both trims' known common endpoint, including the actual chart position.
  const auto rounds_to_endpoint = [&](const TrimBorder &border, int end,
                                      const Curve &opponent, Vec3 stored) {
    const Surface fence = uv_line_plane(opponent);
    work.visit(2);
    const auto first = detail::exact::line_plane_value(fence, border.map, 0);
    const auto last = detail::exact::line_plane_value(fence, border.map, 1);
    if (!first || !last) {
      return false;
    }
    auto denominator = *last;
    Expansion numerator{0};
    if (!detail::exact::accumulate_scaled(numerator, *first, -1) ||
        !detail::exact::accumulate_scaled(denominator, *first, -1) ||
        detail::exact::rounded_ratio(numerator, denominator) != end_parameter(border.edge, end))
    {
      return false;
    }
    for (int axis = 0; axis < 2; ++axis) {
      work.visit();
      Expansion coord{0};
      if (!detail::exact::accumulate_scaled(coord, denominator, border.map.origin[axis]) ||
          !detail::exact::accumulate_scaled(coord, numerator, border.map.u[axis]) ||
          detail::exact::rounded_ratio(coord, denominator) != stored[axis])
      {
        return false;
      }
    }
    return true;
  };
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < 2; ++j) {
      if (!a.edge.vertices[i] || a.edge.vertices[i] != b.edge.vertices[j]) {
        continue;
      }
      const double ta = end_parameter(a.edge, i), tb = end_parameter(b.edge, j);
      const Vec3 chart = evaluate(a.map, ta);
      if (chart != evaluate(b.map, tb)) {
        continue;
      }
      // Collinear trims can meet at an existing vertex without overlapping.
      // One coordinate must run in opposite directions from the exact joint.
      if (exact_point(a.map, ta, chart, work) && exact_point(b.map, tb, chart, work)) {
        for (int axis = 0; axis < 2; ++axis) {
          work.visit(2);
          const auto first = product_sum_sign(
              {{a.map.u[axis], end_parameter(a.edge, 1 - i)}, {-a.map.u[axis], ta}});
          const auto second = product_sum_sign(
              {{b.map.u[axis], end_parameter(b.edge, 1 - j)}, {-b.map.u[axis], tb}});
          if (first && second && *first * *second == -1) {
            return true;
          }
        }
      }
      if (rounds_to_endpoint(a, i, b.map, chart) && rounds_to_endpoint(b, j, a.map, chart)) {
        return true;
      }
    }
  }
  return false;
}

/** A proper crossing of two straight UV maps has just one possible junction.
 * Prove both native parameters and their shared original spatial position. */
std::optional<IntersectionEvent> spline_map_crossing(const TrimBorder &a,
                                                     const TrimBorder &b,
                                                     ClipWork &work)
{
  const auto within = [&](const TrimBorder &first, const TrimBorder &second)
      -> std::optional<double> {
    const auto root = detail::isolate_line_plane_root(
        uv_line_plane(second.map), first.map, [&]() { work.visit(); });
    if (!root || root->lower != root->upper ||
        !(std::min(first.edge.start, first.edge.end) < root->parameter &&
          root->parameter < std::max(first.edge.start, first.edge.end)))
    {
      return {};
    }
    return root->parameter;
  };
  const auto at = within(a, b), bt = within(b, a);
  if (!at || !bt) {
    return {};
  }
  const Vec3 uv = evaluate(a.map, *at);
  if (!exact_point(a.map, *at, uv, work) || !exact_point(b.map, *bt, uv, work)) {
    return {};
  }
  const Vec3 point = evaluate(a.spatial, *at);
  if (!exact_point(a.spatial, *at, point, work) || !exact_point(b.spatial, *bt, point, work)) {
    return {};
  }
  return IntersectionEvent{0, point, {{a.edge.id, *at}, {b.edge.id, *bt}}};
}

bool disjoint_bounds(const SurfaceBounds &a, const SurfaceBounds &b, double tolerance)
{
  for (int axis = 0; axis < 3; ++axis) {
    const double low = std::min(a.max[axis], b.max[axis]);
    const double high = std::max(a.min[axis], b.min[axis]);
    if (std::nextafter(high-low,-INFINITY) > tolerance)
      return true;
  }
  return false;
}

std::optional<SurfaceBounds> bound_trim_curve(
    const Curve &curve, double start, double end, ClipWork &work)
{
  if (curve.kind == CurveKind::BSpline) {
    const auto &spline = *curve.spline;
    if (spline.degree > 32) return {};
    const auto [low, high] = std::minmax(start, end);
    const auto first = std::upper_bound(spline.knots.begin(), spline.knots.end(), low);
    const auto last = std::upper_bound(first, spline.knots.end(), high);
    const size_t order = spline.degree + 1;
    // The bound skips empty spans at repeated knots. Charge for visiting
    // each knot, then charge for evaluation only on the active spans.
    work.visit(size_t(last - first) + 1);
    size_t active_spans = 1;
    for (auto knot = first; knot != last; ++knot) {
      active_spans += knot == first || *knot != *(knot - 1);
    }
    work.visit(active_spans * (order * order - 1));
  }
  else {
    work.visit();
  }
  return bound_curve(curve, start, end);
}

std::optional<SurfaceBounds> bound_trim_outline(std::span<const TrimBorder> outer,
                                                ClipWork &work,
                                                bool chart = false)
{
  SurfaceBounds extent{{INFINITY, INFINITY, INFINITY}, {-INFINITY, -INFINITY, -INFINITY}};
  // A linear coordinate reaches its extrema on the outer boundary of a
  // bounded planar region. Holes only remove material from that region.
  for (const TrimBorder &border : outer) {
    const auto box = bound_trim_curve(chart ? border.map : border.spatial,
                                      border.edge.start, border.edge.end, work);
    if (!box) return {};
    for (int axis = 0; axis < 3; ++axis) {
      extent.min[axis] = std::min(extent.min[axis], box->min[axis]);
      extent.max[axis] = std::max(extent.max[axis], box->max[axis]);
    }
  }
  return extent;
}

bool section_matches_planar_trim(const Curve &section,
                                 const std::array<double, 2> &interval,
                                 const SurfaceBounds &bounds,
                                 const FaceTrim &trim,
                                 double tolerance,
                                 bool inside,
                                 ClipWork &work)
{
  struct Interval {
    double start, end;
    int depth;
  };
  std::vector<Interval> pending{{interval[0], interval[1], 0}};
  const auto &projection = *trim.projection;
  while (!pending.empty()) {
    const auto [start, end, depth] = pending.back();
    pending.pop_back();
    const auto box = depth == 0 ? std::optional(bounds) : bound_trim_curve(section, start, end, work);
    if (!box || !work.predicates) return false;
    SurfaceUV low, high;
    for (int axis = 0; axis < 2; ++axis) {
      const int coord = projection.axis(axis);
      // The original spline section lies within the verified mapping error.
      low[axis] = std::nextafter(box->min[coord] - tolerance, -INFINITY);
      high[axis] = std::nextafter(box->max[coord] + tolerance, INFINITY);
    }
    const auto location = trim.classifier.classify_rectangle(
        low, high, std::max(uv_tolerance, tolerance), work.predicates);
    work.predicates -= location.visited;
    if (location.status == UVArrangementStatus::Success && location.inside == inside) continue;
    const double middle = std::midpoint(start, end);
    if (location.status != UVArrangementStatus::Uncertain || depth == 16 ||
        middle == start || middle == end)
    {
      return false;
    }
    pending.push_back({middle, end, depth + 1});
    pending.push_back({start, middle, depth + 1});
  }
  return true;
}

/* Every work item covers one pair of original parameter intervals. Subdivision
 * only proves separation. Any pair of intervals that might touch prevents success. */
bool spline_trims_clear(const Curve &a, const Edge &a_edge,
                        const Curve &b, const Edge &b_edge,
                        double tolerance, ClipWork &work)
{
  struct Piece {
    double low, high;
    SurfaceBounds bounds;
  };
  auto piece = [&](const Curve &curve, double low, double high) -> std::optional<Piece> {
    const auto bounds = bound_trim_curve(curve, low, high, work);
    return bounds ? std::optional(Piece{low, high, *bounds}) : std::nullopt;
  };
  const auto first = piece(a, std::min(a_edge.start, a_edge.end), std::max(a_edge.start, a_edge.end));
  const auto second = piece(b, std::min(b_edge.start, b_edge.end), std::max(b_edge.start, b_edge.end));
  if (!first || !second) {
    return false;
  }
  struct Pair {
    std::array<Piece, 2> pieces;
    int depth;
  };
  std::vector<Pair> pending{{{*first, *second}, 0}};
  while (!pending.empty()) {
    auto [pieces, depth] = pending.back();
    pending.pop_back();
    if (disjoint_bounds(pieces[0].bounds, pieces[1].bounds, tolerance)) {
      continue;
    }
    if (depth == 40) {
      return false;
    }
    const auto can_split = [](const Piece &piece) {
      return std::nextafter(piece.low, piece.high) < piece.high;
    };
    int axis = depth % 2;
    if (!can_split(pieces[axis])) {
      axis = 1 - axis;
    }
    const Piece original = pieces[axis];
    if (!can_split(original)) {
      return false;
    }
    const Curve &curve = axis == 0 ? a : b;
    const double mid = std::midpoint(original.low, original.high);
    const auto left = piece(curve, original.low, mid);
    const auto right = piece(curve, mid, original.high);
    if (!left || !right) {
      return false;
    }
    pieces[axis] = *left;
    pending.push_back({pieces, depth + 1});
    pieces[axis] = *right;
    pending.push_back({pieces, depth + 1});
  }
  return true;
}

void accumulate_product(Expansion &sum,
                        const Expansion &a,
                        const Expansion &b,
                        int sign,
                        ClipWork &work)
{
  for (long double term : b) {
    work.visit();
    require(detail::exact::accumulate_scaled(sum, a, sign * term),
            "Spline common basis exceeded exact arithmetic");
  }
}

// The value at t is (offset + slope * t) / denominator.
struct ExactAffineMap {
  Expansion offset;
  Expansion slope;
  Expansion denominator;
};

Expansion greville_difference(const RationalBSplineCurve &spline, size_t i, ClipWork &work)
{
  Expansion result{0};
  for (int j = 1; j <= spline.degree; ++j) {
    work.visit();
    const auto term = detail::exact::product_sum({{spline.knots[i + j]}, {-spline.knots[j]}});
    require(term && detail::exact::accumulate_scaled(result, *term, 1),
            "Spline common coordinate exceeded exact arithmetic");
  }
  return result;
}

Expansion pole_difference(Expansion a, const Expansion &b, ClipWork &work)
{
  work.visit();
  require(detail::exact::accumulate_scaled(a, b, -1),
          "Spline common coordinate exceeded exact arithmetic");
  return a;
}

Expansion affine_fit_residual(const Expansion &pole_delta,
                              const Expansion &last_pole_delta,
                              const Expansion &knot_delta,
                              const Expansion &last_knot_delta,
                              ClipWork &work)
{
  Expansion residual{0};
  accumulate_product(residual, pole_delta, last_knot_delta, 1, work);
  accumulate_product(residual, last_pole_delta, knot_delta, -1, work);
  return residual;
}

/** The Greville coordinates are the B-spline coefficients of the parameter.
 * Compare against them without dividing or rounding the affine slope. */
std::optional<ExactAffineMap> fit_spline_affine_coordinate(const RationalBSplineCurve &spline,
                                                          const auto &pole,
                                                          ClipWork &work)
{
  const size_t last = spline.poles.size() - 1;
  const Expansion first_pole = pole(spline.poles.front());
  const Expansion pole_span = pole_difference(pole(spline.poles.back()), first_pole, work);
  if (pole_span.back() == 0) {
    return {};
  }
  const Expansion knot_span = greville_difference(spline, last, work);
  for (size_t i = 1; i < last; ++i) {
    const Expansion offset = pole_difference(pole(spline.poles[i]), first_pole, work);
    const Expansion knot_delta = greville_difference(spline, i, work);
    if (affine_fit_residual(offset, pole_span, knot_delta, knot_span, work).back() != 0) {
      return {};
    }
  }
  // The Greville coordinates divide the knot sums by the degree.
  Expansion offset{0}, slope{0};
  work.visit();
  require(knot_span.back() > 0 &&
              detail::exact::accumulate_scaled(slope, pole_span, spline.degree),
          "Spline common coordinate exceeded exact arithmetic");
  accumulate_product(offset, first_pole, knot_span, 1, work);
  for (int j = 1; j <= spline.degree; ++j) {
    work.visit();
    require(detail::exact::accumulate_scaled(offset, pole_span, -spline.knots[j]),
            "Spline common coordinate exceeded exact arithmetic");
  }
  return ExactAffineMap{std::move(offset), std::move(slope), knot_span};
}

std::optional<ExactAffineMap> spline_affine_coordinate(const RationalBSplineCurve &spline,
                                                      int axis,
                                                      ClipWork &work)
{
  return fit_spline_affine_coordinate(spline, [axis](Vec3 p) { return Expansion{p[axis]}; }, work);
}

/** Any affine projection must annihilate every residual of the planar
 * Greville fit. One nonzero residual determines the only possible direction. */
std::optional<std::array<Expansion, 2>> spline_bend(const RationalBSplineCurve &spline,
                                                   PlaneProjection plane,
                                                   ClipWork &work)
{
  const size_t last = spline.poles.size() - 1;
  const Expansion knot_span = greville_difference(spline, last, work);
  const Vec3 first = spline.poles.front(), end = spline.poles.back();
  const std::array pole_span{
      pole_difference({end[plane.axis(0)]}, {first[plane.axis(0)]}, work),
      pole_difference({end[plane.axis(1)]}, {first[plane.axis(1)]}, work)};
  for (size_t i = 1; i < last; ++i) {
    const Expansion knot_delta = greville_difference(spline, i, work);
    std::array<Expansion, 2> residual;
    for (int j = 0; j < 2; ++j) {
      const int axis = plane.axis(j);
      const Expansion pole_delta = pole_difference({spline.poles[i][axis]}, {first[axis]}, work);
      residual[j] = affine_fit_residual(pole_delta, pole_span[j], knot_delta, knot_span, work);
    }
    if (residual[0].back() != 0 || residual[1].back() != 0) {
      return residual;
    }
  }
  return {};
}

Expansion oblique_coordinate(const Expansion &u,
                              const Expansion &v,
                              const std::optional<std::array<Expansion, 2>> &bend,
                              ClipWork &work)
{
  Expansion value{0};
  if (bend) {
    accumulate_product(value, u, (*bend)[1], 1, work);
    accumulate_product(value, v, (*bend)[0], -1, work);
  }
  else {
    work.visit(2);
    require(detail::exact::accumulate_scaled(value, u, 1) &&
                detail::exact::accumulate_scaled(value, v, 1),
            "Spline oblique coordinate exceeded exact arithmetic");
  }
  return value;
}

bool uniform_weights(const RationalBSplineCurve &spline)
{
  return std::all_of(spline.weights.begin(), spline.weights.end(), [&](double weight) {
    return weight == spline.weights.front();
  });
}

Expansion coordinate_difference(const Expansion &a,
                                const Expansion &a_weight,
                                const Expansion &b,
                                const Expansion &b_weight,
                                ClipWork &work)
{
  Expansion numerator{0};
  accumulate_product(numerator, a, b_weight, 1, work);
  accumulate_product(numerator, b, a_weight, -1, work);
  return numerator;
}

/** Map a parameter to the parameter of the other spline at the same
 * coordinate. Both coordinates have already been proved nonconstant. */
ExactAffineMap spline_parameter_map(const ExactAffineMap &from,
                                    const ExactAffineMap &to,
                                    ClipWork &work)
{
  ExactAffineMap result{
      coordinate_difference(from.offset, from.denominator, to.offset, to.denominator, work),
      {0},
      {0}};
  accumulate_product(result.slope, from.slope, to.denominator, 1, work);
  accumulate_product(result.denominator, from.denominator, to.slope, 1, work);
  return result;
}

std::optional<double> exact_spline_parameter(const ExactAffineMap &map, double t, ClipWork &work)
{
  Expansion numerator = map.offset;
  work.visit();
  require(detail::exact::accumulate_scaled(numerator, map.slope, t),
          "Spline parameter map exceeded exact arithmetic");
  const auto value = detail::exact::rounded_ratio(numerator, map.denominator);
  if (!value || !detail::exact::accumulate_scaled(numerator, map.denominator, -*value) ||
      numerator.back() != 0)
  {
    return {};
  }
  return value;
}

bool identity_spline_parameter_map(const ExactAffineMap &map, ClipWork &work)
{
  if (map.offset.back() != 0) {
    return false;
  }
  Expansion residual = map.slope;
  work.visit();
  require(detail::exact::accumulate_scaled(residual, map.denominator, -1),
          "Spline parameter map exceeded exact arithmetic");
  return residual.back() == 0;
}

using detail::ExactSplineCoefficient;

/** Homogeneous polynomial coefficients with a single positive scale for
 * the entire span. The blossom's knot denominators are independent of its
 * arguments, so that scale cancels in a coordinate ratio. */
using HomogeneousSplinePoint = std::array<Expansion, 4>;

std::array<HomogeneousSplinePoint, detail::max_exact_spline_degree + 1> homogeneous_bernstein_span(
    const RationalBSplineCurve &curve, double from, double to, ClipWork &work)
{
  std::array<HomogeneousSplinePoint, detail::max_exact_spline_degree + 1> coefficients;
  const size_t span = spline_span_at(curve, from);
  for (int i = 0; i <= curve.degree; ++i) {
    std::array<double, detail::max_exact_spline_degree> parameters;
    std::fill_n(parameters.begin(), curve.degree - i, from);
    std::fill_n(parameters.begin() + curve.degree - i, i, to);
    coefficients[i] = detail::exact_spline_blossom(
        curve, span, std::span(parameters).first(curve.degree), [&]() { work.visit(); });
  }
  return coefficients;
}

std::array<ExactSplineCoefficient, detail::max_exact_spline_degree + 1> spline_bernstein_span(
    const RationalBSplineCurve &curve, int axis, double from, double to, int degree, ClipWork &work)
{
  auto homogeneous = homogeneous_bernstein_span(curve, from, to, work);
  std::array<ExactSplineCoefficient, detail::max_exact_spline_degree + 1> coefficients;
  for (int i = 0; i <= curve.degree; ++i) {
    coefficients[i] = {std::move(homogeneous[i][axis]), std::move(homogeneous[i][3])};
  }
  // Elevate in Bernstein form. A new interior coefficient is the exact
  // weighted average of the two adjacent coefficients in the old degree.
  for (int order = curve.degree + 1; order <= degree; ++order) {
    coefficients[order] = coefficients[order - 1];
    for (int i = order - 1; i > 0; --i) {
      const auto &left = coefficients[i - 1];
      const auto &right = coefficients[i];
      Expansion left_weight{0}, right_weight{0};
      work.visit(2);
      require(detail::exact::accumulate_scaled(left_weight, right.denominator, i) &&
                  detail::exact::accumulate_scaled(right_weight, left.denominator, order - i),
              "Spline degree elevation exceeded exact arithmetic");
      ExactSplineCoefficient elevated{{0}, {0}};
      accumulate_product(elevated.numerator, left.numerator, left_weight, 1, work);
      accumulate_product(elevated.numerator, right.numerator, right_weight, 1, work);
      Expansion denominator{0};
      accumulate_product(denominator, left.denominator, right.denominator, 1, work);
      work.visit();
      require(detail::exact::accumulate_scaled(elevated.denominator, denominator, order),
              "Spline degree elevation exceeded exact arithmetic");
      coefficients[i] = std::move(elevated);
    }
  }
  return coefficients;
}

template<size_t Axes> struct RationalAffineFit {
  std::array<ExactAffineMap, Axes> maps;
  std::optional<std::array<Expansion, Axes>> residual;
};

/** Test N(t) = W(t) * (offset + slope * t) / denominator on every native
 * knot span. For two coordinates, report both components of the first
 * nonzero residual in the same basis so they define a direction together. */
template<size_t Axes>
RationalAffineFit<Axes> rational_spline_affine_fit(const RationalBSplineCurve &spline,
                                                 const auto &project,
                                                 ClipWork &work)
{
  const double low = spline.knots[spline.degree], high = spline.knots[spline.poles.size()];
  const auto first = exact_spline_position(spline, low, work);
  const auto last = exact_spline_position(spline, high, work);
  const auto first_coordinates = project(first), last_coordinates = project(last);
  const Expansion width = pole_difference({high}, {low}, work);
  Expansion weight_times_width{0}, denominator{0};
  accumulate_product(weight_times_width, last[3], width, 1, work);
  accumulate_product(denominator, first[3], weight_times_width, 1, work);
  RationalAffineFit<Axes> fit;
  for (size_t axis = 0; axis < Axes; ++axis) {
    ExactAffineMap &map = fit.maps[axis];
    map = {{0},
           coordinate_difference(last_coordinates[axis], last[3],
                                 first_coordinates[axis], first[3], work),
           denominator};
    accumulate_product(map.offset, first_coordinates[axis], weight_times_width, 1, work);
    work.visit();
    require(detail::exact::accumulate_scaled(map.offset, map.slope, -low),
            "Rational spline coordinate exceeded exact arithmetic");
  }
  if constexpr (Axes == 1) {
    if (fit.maps[0].slope.back() == 0) {
      return fit;
    }
  }

  const int degree = spline.degree;
  for (size_t span = size_t(degree); span < spline.poles.size(); ++span) {
    work.visit();
    const double a = spline.knots[span], b = spline.knots[span + 1];
    if (!(a < b)) {
      continue;
    }
    const auto c = homogeneous_bernstein_span(spline, a, b, work);
    std::array<std::array<Expansion, Axes>, detail::max_exact_spline_degree + 1> coefficients;
    for (int i = 0; i <= degree; ++i) {
      coefficients[i] = project(c[i]);
    }
    std::array<std::array<Expansion, 2>, Axes> chart;
    for (size_t axis = 0; axis < Axes; ++axis) {
      const auto &map = fit.maps[axis];
      chart[axis] = {map.offset, map.offset};
      work.visit(2);
      require(detail::exact::accumulate_scaled(chart[axis][0], map.slope, a) &&
                  detail::exact::accumulate_scaled(chart[axis][1], map.slope, b),
              "Rational spline coordinate exceeded exact arithmetic");
    }

    // Both sides are in degree d+1. Multiply the Bernstein product
    // coefficients by d+1 to compare without dividing.
    for (int i = 0; i <= degree + 1; ++i) {
      std::array<Expansion, Axes> residual;
      for (size_t axis = 0; axis < Axes; ++axis) {
        residual[axis] = {0};
        for (int j = std::max(0, i - degree); j <= std::min(i, 1); ++j) {
          const auto delta = coordinate_difference(coefficients[i - j][axis], c[i - j][3],
                                                   chart[axis][j], denominator, work);
          work.visit();
          require(detail::exact::accumulate_scaled(
                      residual[axis], delta, j == 0 ? degree + 1 - i : i),
                  "Rational spline coordinate exceeded exact arithmetic");
        }
      }
      if (std::any_of(residual.begin(), residual.end(), [](const Expansion &value) {
            return value.back() != 0;
          }))
      {
        fit.residual = std::move(residual);
        return fit;
      }
    }
  }
  return fit;
}

std::optional<ExactAffineMap> fit_rational_spline_affine_coordinate(
    const RationalBSplineCurve &spline, const auto &project, ClipWork &work)
{
  auto fit = rational_spline_affine_fit<1>(spline, project, work);
  if (fit.residual || fit.maps[0].slope.back() == 0) {
    return {};
  }
  return std::move(fit.maps[0]);
}

std::optional<ExactAffineMap> affine_spline_axis(const RationalBSplineCurve &spline,
                                                bool uniform,
                                                int axis,
                                                ClipWork &work)
{
  if (uniform) {
    return spline_affine_coordinate(spline, axis, work);
  }
  const auto project = [axis](const HomogeneousSplinePoint &p) { return std::array{p[axis]}; };
  return fit_rational_spline_affine_coordinate(spline, project, work);
}

std::optional<std::array<Expansion, 2>> planar_spline_bend(const RationalBSplineCurve &spline,
                                                          bool uniform,
                                                          PlaneProjection projection,
                                                          ClipWork &work)
{
  if (uniform) {
    return spline_bend(spline, projection, work);
  }
  const auto project = [&](const HomogeneousSplinePoint &p) {
    return std::array{p[projection.axis(0)], p[projection.axis(1)]};
  };
  return rational_spline_affine_fit<2>(spline, project, work).residual;
}

std::optional<ExactAffineMap> affine_spline_oblique_coordinate(
    const RationalBSplineCurve &spline,
    bool uniform,
    PlaneProjection projection,
    const std::optional<std::array<Expansion, 2>> &bend,
    ClipWork &work)
{
  const int u = projection.axis(0), v = projection.axis(1);
  if (uniform) {
    const auto project = [&](Vec3 p) { return oblique_coordinate({p[u]}, {p[v]}, bend, work); };
    return fit_spline_affine_coordinate(spline, project, work);
  }
  const auto project = [&](const HomogeneousSplinePoint &p) {
    return std::array{oblique_coordinate(p[u], p[v], bend, work)};
  };
  return fit_rational_spline_affine_coordinate(spline, project, work);
}

bool shared_spline_trims_clear(const Curve &first,
                               const Edge &first_edge,
                               const Curve &second,
                               const Edge &second_edge,
                               ClipWork &work)
{
  const auto [first_low, first_high] = std::minmax(first_edge.start, first_edge.end);
  const auto [second_low, second_high] = std::minmax(second_edge.start, second_edge.end);
  const double low = std::max(first_low, second_low);
  const double high = std::min(first_high, second_high);
  if (low < high ||
      (low == high && first_edge.vertices[low == first_edge.start ? 0 : 1] !=
                          second_edge.vertices[low == second_edge.start ? 0 : 1]))
  {
    return false;
  }
  const auto &a = *first.spline;
  const auto &b = *second.spline;
  if (a.degree != b.degree || a.poles.size() != b.poles.size()) {
    return false;
  }
  work.visit(a.knots.size() + a.poles.size() + a.weights.size() + b.weights.size());
  const bool both_uniform = uniform_weights(a) && uniform_weights(b);
  if (a.knots != b.knots || a.poles != b.poles ||
      (!both_uniform && (a.degree > detail::max_exact_spline_degree || a.weights != b.weights)))
  {
    return false;
  }
  // The common carrier is injective if any coordinate varies affinely.
  for (int axis = 0; axis < 3; ++axis) {
    if (affine_spline_axis(a, both_uniform, axis, work)) {
      return true;
    }
  }
  for (int omitted = 0; omitted < 3; ++omitted) {
    const PlaneProjection projection{omitted};
    const auto bend = planar_spline_bend(a, both_uniform, projection, work);
    if (bend && affine_spline_oblique_coordinate(a, both_uniform, projection, bend, work)) {
      return true;
    }
  }
  return false;
}

int binomial(int n, int k)
{
  int value = 1;
  for (int i = 1; i <= k; ++i) {
    value = value * (n - i + 1) / i;
  }
  return value;
}

/** Cross multiply the ordinates to form a polynomial with their exact
 * zeros. Both weight functions are positive on every retained span. */
std::vector<ExactSplineCoefficient> rational_spline_difference_span(
    const RationalBSplineCurve &a,
    const RationalBSplineCurve &b,
    int axis,
    double from,
    double to,
    ClipWork &work)
{
  const auto first = homogeneous_bernstein_span(a, from, to, work);
  const auto second = homogeneous_bernstein_span(b, from, to, work);
  const int degree = a.degree + b.degree;
  std::vector<ExactSplineCoefficient> result(degree + 1);
  for (int k = 0; k <= degree; ++k) {
    result[k] = {{0}, {static_cast<long double>(binomial(degree, k))}};
  }
  for (int i = 0; i <= a.degree; ++i) {
    for (int j = 0; j <= b.degree; ++j) {
      const auto &ai = first[i];
      const auto &bj = second[j];
      const auto delta = coordinate_difference(ai[axis], ai[3], bj[axis], bj[3], work);
      work.visit();
      require(detail::exact::accumulate_scaled(
                  result[i + j].numerator, delta, binomial(a.degree, i) * binomial(b.degree, j)),
              "Rational spline difference exceeded exact arithmetic");
    }
  }
  return result;
}

/** Express the difference on each common knot span. Keep coefficients as
 * exact ratios so restricting a span does not require representable doubles. */
SplinePlaneIntersection spline_difference_roots(const RationalBSplineCurve &a,
                                                const RationalBSplineCurve &b,
                                                int axis,
                                                double low,
                                                double high,
                                                bool both_uniform,
                                                ClipWork &work,
                                                double rounding_tolerance = 0)
{
  const int degree = both_uniform ? std::max(a.degree, b.degree) : a.degree + b.degree;
  std::set<double> knots{low, high};
  for (const auto *curve : {&a, &b}) {
    auto first = std::upper_bound(curve->knots.begin(), curve->knots.end(), low);
    const auto last = std::lower_bound(first, curve->knots.end(), high);
    work.visit(size_t(last - first));
    knots.insert(first, last);
  }
  require((knots.size() - 1) * degree + 1 <= 131072,
          "Spline difference exceeded its control point limit");
  const std::vector<double> breaks(knots.begin(), knots.end());
  const auto bernstein_span = [&](double from, double to) {
    if (!both_uniform) {
      return rational_spline_difference_span(a, b, axis, from, to, work);
    }
    const auto first = spline_bernstein_span(a, axis, from, to, degree, work);
    const auto second = spline_bernstein_span(b, axis, from, to, degree, work);
    std::vector<ExactSplineCoefficient> difference;
    difference.reserve(degree + 1);
    for (int i = 0; i <= degree; ++i) {
      const auto &ai = first[i];
      const auto &bi = second[i];
      auto numerator = coordinate_difference(ai.numerator, ai.denominator,
                                             bi.numerator, bi.denominator, work);
      Expansion denominator{0};
      accumulate_product(denominator, ai.denominator, bi.denominator, 1, work);
      difference.push_back({std::move(numerator), std::move(denominator)});
    }
    return difference;
  };
  const auto is_root = [&](double t) {
    const auto ai = exact_spline_position(a, t, work);
    const auto bi = exact_spline_position(b, t, work);
    return coordinate_difference(ai[axis], ai[3], bi[axis], bi[3], work).back() == 0;
  };
  return detail::isolate_exact_spline_roots(
      breaks,
      bernstein_span,
      is_root,
      {rounding_tolerance, work.visits, work.coefficients, rounding_tolerance > 0},
      work.charge_root_work ? &work.predicates : nullptr);
}

ExactAffineMap inverse_spline_parameter_map(const ExactAffineMap &map)
{
  ExactAffineMap inverse{map.offset, map.denominator, map.slope};
  for (long double &term : inverse.offset) {
    term = -term;
  }
  return inverse;
}

/** Given denom * s = offset + slope * t, use slope * t and
 * denom * s - offset as the shared parameter. A common power of two
 * controls the scale without introducing a new denominator. */
std::array<ExactAffineMap, 2> common_spline_parameter_maps(const ExactAffineMap &first_to_second)
{
  const long double magnitude = std::max({std::abs(first_to_second.slope.back()),
                                          std::abs(first_to_second.denominator.back()),
                                          std::abs(first_to_second.offset.back())});
  int exponent;
  std::frexp(magnitude, &exponent);
  const Expansion scale{std::ldexp(1.L, exponent - 1)};
  auto inverse = inverse_spline_parameter_map(first_to_second);
  return {ExactAffineMap{{0}, first_to_second.slope, scale},
          ExactAffineMap{std::move(inverse.offset), first_to_second.denominator, scale}};
}

struct SplineAlignment {
  double low, high;
  std::array<std::optional<RationalBSplineCurve>, 2> mapped;
};

std::optional<SplineAlignment> align_spline_parameters(
    const std::array<const Edge *, 2> &intervals,
    const std::array<const RationalBSplineCurve *, 2> &curves,
    const std::array<const ExactAffineMap *, 2> &maps,
    ClipWork &work)
{
  SplineAlignment result{-std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::infinity(), {}};
  for (int i = 0; i < 2; ++i) {
    const Edge &interval = *intervals[i];
    const auto start = maps[i] ? exact_spline_parameter(*maps[i], interval.start, work) :
                                 interval.start;
    const auto end = maps[i] ? exact_spline_parameter(*maps[i], interval.end, work) : interval.end;
    if (!start || !end) {
      return {};
    }
    result.low = std::max(result.low, std::min(*start, *end));
    result.high = std::min(result.high, std::max(*start, *end));
  }
  if (result.low >= result.high) {
    return result;
  }
  for (int i = 0; i < 2; ++i) {
    if (!maps[i]) {
      continue;
    }
    // An exact affine change of knots preserves the spline basis under the
    // parameter map. Reverse the controls and knots for a decreasing map.
    RationalBSplineCurve &curve = result.mapped[i].emplace(*curves[i]);
    for (double &knot : curve.knots) {
      const auto value = exact_spline_parameter(*maps[i], knot, work);
      if (!value) {
        return {};
      }
      knot = *value;
    }
    if (curve.knots.front() > curve.knots.back()) {
      std::reverse(curve.knots.begin(), curve.knots.end());
      std::reverse(curve.poles.begin(), curve.poles.end());
      std::reverse(curve.weights.begin(), curve.weights.end());
    }
  }
  return result;
}

/** Align both spline graphs by a shared affine coordinate.
 * Subtract the other projected coordinate and isolate all of its zeros. */
std::optional<std::vector<std::array<double, 2>>> spline_graph_crossings(
    const Curve &section,
    const Edge &interval,
    const Curve &border,
    const Edge &border_interval,
    PlaneProjection projection,
    ClipWork &work,
    bool report_single_endpoint,
    RoundedGraphCrossings *rounded)
{
  const auto &a = *section.spline;
  const auto &b = *border.spline;
  if (std::max(a.degree, b.degree) > detail::max_exact_spline_degree) {
    return {};
  }
  work.visit(a.knots.size() + b.knots.size() + a.weights.size() + b.weights.size());
  const bool a_uniform = uniform_weights(a), b_uniform = uniform_weights(b);
  const bool both_uniform = a_uniform && b_uniform;
  const bool same_native_basis = both_uniform && a.degree == b.degree && a.knots == b.knots;
  int ordinate = -1;
  std::optional<ExactAffineMap> from_border, to_border;
  auto select_coordinate = [&](const ExactAffineMap &a_coordinate,
                               const ExactAffineMap &b_coordinate,
                               int other_axis) {
    auto map = spline_parameter_map(b_coordinate, a_coordinate, work);
    if (identity_spline_parameter_map(map, work)) {
      ordinate = other_axis;
      from_border.reset();
      to_border.reset();
      return true;
    }
    if (ordinate < 0) {
      ordinate = other_axis;
      from_border = std::move(map);
      to_border = inverse_spline_parameter_map(*from_border);
    }
    return false;
  };
  for (int i = 0; i < 2; ++i) {
    const int axis = projection.axis(i);
    const auto a_coordinate = affine_spline_axis(a, a_uniform, axis, work);
    if (!a_coordinate) {
      continue;
    }
    if (same_native_basis &&
        std::equal(a.poles.begin(), a.poles.end(), b.poles.begin(),
                   [axis](Vec3 p, Vec3 q) { return p[axis] == q[axis]; }))
    {
      ordinate = projection.axis(1 - i);
      from_border.reset();
      to_border.reset();
      break;
    }
    const auto b_coordinate = affine_spline_axis(b, b_uniform, axis, work);
    if (b_coordinate && select_coordinate(*a_coordinate, *b_coordinate, projection.axis(1 - i))) {
      break;
    }
  }
  if (ordinate < 0) {
    auto bend = planar_spline_bend(a, a_uniform, projection, work);
    if (!bend) {
      bend = planar_spline_bend(b, b_uniform, projection, work);
    }
    // If both curves are straight in the chart, earlier checks already
    // handled common axes. The sum of the two axes handles the remaining
    // case where each line varies along a different axis.
    const auto a_coordinate = affine_spline_oblique_coordinate(
        a, a_uniform, projection, bend, work);
    const auto b_coordinate = affine_spline_oblique_coordinate(
        b, b_uniform, projection, bend, work);
    if (!a_coordinate || !b_coordinate) {
      return {};
    }
    // Keep an independent ordinate for the one-dimensional root test.
    const int other_axis = projection.axis(!bend || (*bend)[1].back() != 0 ? 1 : 0);
    select_coordinate(*a_coordinate, *b_coordinate, other_axis);
  }
  const std::array intervals{&interval, &border_interval};
  const std::array curves{&a, &b};
  std::array<const ExactAffineMap *, 2> maps{nullptr, from_border ? &*from_border : nullptr};
  auto alignment = align_spline_parameters(intervals, curves, maps, work);
  if (!alignment && to_border) {
    maps = {&*to_border, nullptr};
    alignment = align_spline_parameters(intervals, curves, maps, work);
  }
  std::optional<std::array<ExactAffineMap, 2>> common;
  if (!alignment && to_border) {
    common = common_spline_parameter_maps(*to_border);
    maps = {&(*common)[0], &(*common)[1]};
    alignment = align_spline_parameters(intervals, curves, maps, work);
  }
  if (!alignment) {
    return {};
  }
  const double low = alignment->low, high = alignment->high;
  if (low > high) {
    return std::vector<std::array<double, 2>>{};
  }
  std::array<std::optional<ExactAffineMap>, 2> to_native;
  for (int i = 0; i < 2; ++i) {
    if (maps[i]) {
      to_native[i] = inverse_spline_parameter_map(*maps[i]);
    }
  }
  const auto [cut_low, cut_high] = std::minmax(interval.start, interval.end);
  const auto [border_low, border_high] = std::minmax(border_interval.start, border_interval.end);
  auto native_parameters = [&](double t) {
    const auto cut = to_native[0] ? exact_spline_parameter(*to_native[0], t, work) : t;
    const auto existing = to_native[1] ? exact_spline_parameter(*to_native[1], t, work) : t;
    require(cut && existing && cut_low <= *cut && *cut <= cut_high &&
                border_low <= *existing && *existing <= border_high,
            "A spline border crossing needs an exact native parameter");
    return std::array{*cut, *existing};
  };
  std::vector<std::array<double, 2>> crossings;
  if (low == high) {
    if (!report_single_endpoint) {
      return {};
    }
    // There is one possible contact in the shared affine coordinate.
    const auto parameters = native_parameters(low);
    const auto first = exact_spline_position(a, parameters[0], work);
    const auto second = exact_spline_position(b, parameters[1], work);
    if (coordinate_difference(first[ordinate], first[3], second[ordinate], second[3], work)
            .back() == 0)
    {
      crossings.push_back(parameters);
    }
    return crossings;
  }

  const auto &first = alignment->mapped[0] ? *alignment->mapped[0] : a;
  const auto &second = alignment->mapped[1] ? *alignment->mapped[1] : b;
  require(work.visits && work.coefficients, "Spline face pair exhausted border root work");
  const auto query = [&](double rounding_tolerance) {
    auto roots = spline_difference_roots(
        first, second, ordinate, low, high, both_uniform, work, rounding_tolerance);
    work.visits -= roots.visited;
    work.coefficients -= roots.coefficient_updates;
    return roots;
  };
  auto roots = query(0);
  const bool common_native_parameter = !maps[0] && !maps[1];
  if (roots.status == SplinePlaneStatus::Unresolved && rounded && common_native_parameter &&
      work.visits && work.coefficients)
  {
    roots = query(rounded->tolerance);
  }
  require(roots.status == SplinePlaneStatus::Complete &&
              roots.intersection.state != EdgePlaneState::Coincident,
          "Could not isolate exact spline border crossings");
  crossings.reserve(roots.roots.size());
  for (const auto &root : roots.roots) {
    if (rounded && common_native_parameter && low < root.lower && root.lower < root.upper &&
        root.upper < high && !root.tangent)
    {
      rounded->roots.push_back(root);
      continue;
    }
    require(root.lower == root.upper && low <= root.parameter && root.parameter <= high,
            "A spline border contact needs an exact root");
    const auto parameters = native_parameters(root.parameter);
    if (root.tangent) {
      // Use the same injective chart as the root search. A planar trim's
      // stored spatial derivatives need not lie in world XY.
      const auto projected_jet = [&](const Curve &curve, double parameter) {
        work.visit();
        auto jet = detail::native_endpoint_jet(curve, parameter, 1);
        require(bool(jet), "Spline border contact needs an exact quadratic tangent");
        jet->origin = projection.project(jet->origin);
        jet->direction = projection.project(jet->direction);
        jet->acceleration = projection.project(jet->acceleration);
        return *jet;
      };
      const auto first_jet = projected_jet(section, parameters[0]);
      auto second_jet = projected_jet(border, parameters[1]);
      auto order = detail::planar_jet_order(first_jet, second_jet);
      if (!order) {
        second_jet.direction = second_jet.direction * -1;
        order = detail::planar_jet_order(first_jet, second_jet);
      }
      require(order && *order != 0, "Spline border contact needs distinct exact curvature");
    }
    crossings.push_back(parameters);
  }
  return crossings;
}

/** A saved straight boundary can have its own spline parameter and rounded
 * controls. Prove the full affine crossing before reusing its rounded world
 * point as an exact split of the section. */
bool cut_affine_spline_border(const TrimBorder &border,
                              const Curve &section,
                              const Edge &interval,
                              double tolerance,
                              ClipWork &work,
                              std::vector<Crossing> &hits)
{
  const auto a = detail::affine_spline_carrier(section);
  const auto b = detail::affine_spline_carrier(border.spatial);
  if (!a || !b) {
    return false;
  }
  work.visit(12);
  const auto root = detail::certify_straight_trim_crossing(*a, Edge{}, *b, Edge{}, tolerance);
  if (!root) {
    return false;
  }
  const auto section_parameter = detail::affine_spline_crossing_parameter(*section.spline, *root, 0);
  auto border_parameter = detail::affine_spline_crossing_parameter(*border.spatial.spline, *root, 1);
  if (!section_parameter || !border_parameter) {
    return false;
  }
  const auto t = detail::exact::rounded_ratio(*section_parameter, root->denominator);
  const auto rim = detail::exact::rounded_ratio(*border_parameter, root->denominator);
  const auto anchor = detail::exact_straight_edge_parameter(
      section, interval, root->position, [&]() { work.visit(); });
  if (!t || !rim || !anchor ||
      !detail::exact::accumulate_scaled(*border_parameter, root->denominator, -*rim) ||
      border_parameter->back() != 0 || evaluate(border.spatial, *rim) != root->position)
  {
    return false;
  }
  const double low = std::min(*anchor, std::nextafter(*t, -INFINITY));
  const double high = std::max(*anchor, std::nextafter(*t, INFINITY));
  if (!(std::min(interval.start, interval.end) < low && high < std::max(interval.start, interval.end) &&
        std::min(border.edge.start, border.edge.end) < *rim &&
        *rim < std::max(border.edge.start, border.edge.end)) ||
      !curve_interval_near_vertex(section, low, high, root->position, tolerance / 16, work) ||
      !curve_interval_near_vertex(border.spatial, *rim, *rim, root->position, tolerance / 16, work))
  {
    return false;
  }
  Crossing hit{*anchor, {border.edge.id, *rim}};
  hit.represented_point = root->position;
  hit.section_parameter_bracket = {low, high};
  hits.push_back(std::move(hit));
  return true;
}

bool cut_planar_spline_border(const Model &source,
                             const TrimBorder &border,
                             const Curve &section,
                             const Edge &interval,
                             PlaneProjection projection,
                             double tolerance,
                             ClipWork &work,
                             std::vector<Crossing> &crossings)
{
  if (cut_affine_spline_border(border, section, interval, tolerance, work, crossings)) {
    return true;
  }
  const double allowance = tolerance / 64;
  RoundedGraphCrossings rounded{allowance, {}};
  const auto roots = spline_graph_crossings(
      section, interval, border.spatial, border.edge, projection, work, false, &rounded);
  if (!roots) {
    return false;
  }
  std::vector<Crossing> proved;
  for (const auto &[cut_t, border_t] : *roots) {
    append_spline_trim_crossing(source, section, border, cut_t, border_t, work, proved);
  }
  for (const auto &root : rounded.roots) {
    const auto [border_low, border_high] = std::minmax(border.edge.start, border.edge.end);
    double low = std::max(border_low, interval.start), high = std::min(border_high, interval.end);
    for (const auto &exact : *roots) {
      work.visit();
      if (exact[0] < root.lower) {
        low = std::max(low, exact[0]);
      }
      else if (root.upper < exact[0]) {
        high = std::min(high, exact[0]);
      }
      else {
        return false;
      }
    }
    for (const auto &other : rounded.roots) {
      work.visit();
      if (other.upper < root.lower) {
        low = std::max(low, other.upper);
      }
      else if (root.upper < other.lower) {
        high = std::min(high, other.lower);
      }
      else if (&other != &root) {
        return false;
      }
    }
    // Even at the nearest stored parameter the point on the rim can round
    // off its own carrier. Find an exact point on that native rim and
    // enclose the original intersection and the candidate together.
    const auto anchor = [&]() -> std::optional<Crossing> {
      double before = root.parameter, after = root.parameter;
      for (int step = 0; step <= 32; ++step) {
        for (double t : {before, after}) {
          if (!(low < t && t < high)) {
            continue;
          }
          const Vec3 position = evaluate(border.spatial, t);
          const double a = std::min(root.lower, t), b = std::max(root.upper, t);
          if (exact_point(border.spatial, t, position, work) &&
              curve_interval_near_vertex(section, a, b, position, allowance, work) &&
              curve_interval_near_vertex(border.spatial, a, b, position, allowance, work))
          {
            SectionJoin join{position, std::nullopt, 0, true, std::array{a, b}};
            return Crossing{t, {border.edge.id, t}, false, std::move(join)};
          }
        }
        before = std::nextafter(before, -INFINITY);
        after = std::nextafter(after, INFINITY);
      }
      return {};
    }();
    if (!anchor) {
      return false;
    }
    proved.push_back(*anchor);
  }
  crossings.insert(crossings.end(), proved.begin(), proved.end());
  return true;
}

bool straight_spline(const Curve &curve)
{
  return curve.kind == CurveKind::BSpline && curve.spline->degree == 1 &&
         curve.spline->poles.size() == 2 && curve.spline->weights[0] == curve.spline->weights[1];
}

bool within_coordinate_rounding(double value, double stored)
{
  double lo = stored, hi = stored;
  for (int i = 0; i < 4; ++i) {
    lo = std::nextafter(lo, -INFINITY);
    hi = std::nextafter(hi, INFINITY);
  }
  return lo <= value && value <= hi;
}

bool within_vertex_rounding(Vec3 point, Vec3 stored, ClipWork &work)
{
  for (int axis = 0; axis < 3; ++axis) {
    work.visit();
    if (!within_coordinate_rounding(point[axis], stored[axis])) {
      return false;
    }
  }
  return true;
}

bool bounds_near_vertex(const SurfaceBounds &bounds, Vec3 stored, long double distance)
{
  for (int axis = 0; axis < 3; ++axis) {
    if (std::max((long double)stored[axis] - bounds.min[axis],
                 (long double)bounds.max[axis] - stored[axis]) > distance)
      return false;
  }
  return true;
}

bool curve_interval_near_vertex(const Curve &curve,
                                double lower,
                                double upper,
                                Vec3 stored,
                                double tolerance,
                                ClipWork &work)
{
  const auto bounds = bound_trim_curve(curve, lower, upper, work);
  return bounds && bounds_near_vertex(*bounds, stored, (long double)tolerance / 16);
}

Id vertex_at_trim_end(const Edge &edge, double parameter)
{
  if (parameter == edge.start) return edge.vertices[0];
  if (parameter == edge.end) return edge.vertices[1];
  return 0;
}

/** Both published cuts must name the same native endpoint. Account for every root of the two stored chart carriers and
 * require any reported root to be in that one endpoint's rounding cell. */
bool represented_line_spline_junction(const Model &model,
                                      const TrimBorder &spline,
                                      const TrimBorder &line,
                                      double tolerance,
                                      ClipWork &work,
                                      std::array<double, 2> *parameters = nullptr)
{
  if (spline.map.spline->degree > detail::max_exact_spline_degree) return false;
  int spline_end = -1, line_end = -1;
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < 2; ++j) {
      if (spline.edge.vertices[i] == line.edge.vertices[j]) {
        if (spline_end != -1) return false;
        spline_end = i;
        line_end = j;
      }
    }
  }
  if (spline_end < 0 || !work.visits || !work.coefficients) return false;
  const double spline_t = end_parameter(spline.edge, spline_end);
  const double line_t = end_parameter(line.edge, line_end);
  const Vec3 stored = vertex(model, spline.edge.vertices[spline_end])->position;
  const Vec3 uv = evaluate(line.map, line_t);
  const Vec3 other = evaluate(spline.map, spline_t);
  if (!within_vertex_rounding(uv, other, work) ||
      !curve_interval_near_vertex(spline.spatial, spline_t, spline_t, stored, tolerance, work) ||
      !curve_interval_near_vertex(line.spatial, line_t, line_t, stored, tolerance, work))
  {
    return false;
  }
  const auto hits = detail::intersect_spline_plane_with_work(
      spline.map, spline.edge, uv_line_plane(line.map),
      {uv_tolerance, work.visits, work.coefficients, true}, &work.predicates, true);
  work.visits -= hits.visited;
  work.coefficients -= hits.coefficient_updates;
  if (hits.status != SplinePlaneStatus::Complete ||
      hits.intersection.state == EdgePlaneState::Coincident || hits.roots.size() > 1)
  {
    return false;
  }
  if (parameters) *parameters = {spline_t, line_t};
  if (hits.roots.empty()) return true;
  const auto &root = hits.roots.front();
  double lo = spline_t, hi = spline_t;
  for (int i = 0; i < 4; ++i) {
    lo = std::nextafter(lo, -INFINITY);
    hi = std::nextafter(hi, INFINITY);
  }
  // A complete root search can prove the only contact is exactly the shared
  // endpoint, even for a fitted spline with a tangent there. The UV region
  // builder still orders the outgoing arcs when they point the same way.
  if ((root.tangent && (root.lower != spline_t || root.upper != spline_t)) ||
      !(lo <= root.lower && root.upper <= hi))
  {
    return false;
  }
  return curve_interval_near_vertex(spline.map, std::min(spline_t, root.lower),
                                     std::max(spline_t, root.upper), uv, uv_tolerance, work);
}

bool spline_chart_junctions(const Model &model,
                            const TrimBorder &first,
                            const TrimBorder &second,
                            double tolerance,
                            ClipWork &work,
                            std::vector<IntersectionEvent> &events)
{
  const bool both_splines = first.map.kind == CurveKind::BSpline &&
                            second.map.kind == CurveKind::BSpline;
  if (!both_splines && (first.map.kind == CurveKind::Line ?
          represented_line_spline_junction(model, second, first, tolerance, work) :
          represented_line_spline_junction(model, first, second, tolerance, work)))
  {
    return true;
  }
  const auto roots = both_splines ?
                         spline_graph_crossings(
                             first.map, first.edge, second.map, second.edge, {2}, work,
                             /*report_single_endpoint=*/true) :
                         std::optional(spline_line_chart_crossings(
                             first.map, first.edge, second.map, second.edge, work, true));
  if (!roots) {
    return spline_trims_clear(first.map, first.edge, second.map, second.edge, uv_tolerance, work);
  }
  for (const auto &[a, b] : *roots) {
    const Vec3 uv = evaluate(first.map, a);
    require(exact_point(first.map, a, uv, work) && exact_point(second.map, b, uv, work),
            "Curved spline junction needs one exact chart point");
    const Id left = vertex_at_trim_end(first.edge, a), right = vertex_at_trim_end(second.edge, b);
    require(!left || !right || left == right,
            "Curved spline junction has distinct native endpoint identities");
    const Vec3 point = evaluate(first.spatial, a);
    const Vec3 other = evaluate(second.spatial, b);
    if (left && left == right)
    {
      // The chart search proved a single existing native endpoint. Both
      // spatial evaluations must still fit its stored roundoff bounds.
      const Vec3 stored = vertex(model, left)->position;
      if ((point == stored || other == stored) &&
          within_vertex_rounding(point, stored, work) &&
          within_vertex_rounding(other, stored, work) &&
          curve_interval_near_vertex(first.spatial, a, a, stored, tolerance, work) &&
          curve_interval_near_vertex(second.spatial, b, b, stored, tolerance, work))
        continue;
    }
    require(exact_point(first.spatial, a, point, work) &&
                exact_point(second.spatial, b, point, work),
            "Curved spline junction needs one exact spatial point");
    const Id anchor = left ? left : right;
    require(!anchor || vertex(model, anchor)->position == point,
            "Curved spline junction disagrees with its original endpoint");
    if (!left || !right) {
      events.push_back({0, point, {{first.edge.id, a}, {second.edge.id, b}}, anchor});
    }
  }
  std::sort(events.begin(), events.end(), [](const auto &a, const auto &b) {
    return a.attachments[0].parameter < b.attachments[0].parameter;
  });
  return true;
}

/** Exact collinearity and a nonconstant affine coordinate prove the spatial
 * spline traverses one straight carrier in the plane projection. */
std::optional<Curve> projected_spline_line(const Curve &spline,
                                           const PlaneProjection projection,
                                           ClipWork &work)
{
  if (spline.kind != CurveKind::BSpline || spline.spline->degree > detail::max_exact_spline_degree) {
    return {};
  }
  const auto &poles = spline.spline->poles;
  const Curve line{0, CurveKind::Line, poles.front(), poles.back() - poles.front()};
  if (!exact_point(line, 1, poles.back(), work)) {
    return {};
  }
  const int x = projection.axis(0), y = projection.axis(1);
  const int axis = std::abs(line.u[x]) < std::abs(line.u[y]) ? y : x;
  if (!line.u[axis] ||
      (!straight_spline(spline) &&
       !affine_spline_axis(*spline.spline, uniform_weights(*spline.spline), axis, work)))
  {
    return {};
  }
  Surface fence;
  fence.origin = line.origin;
  fence.u = line.u;
  fence.v[projection.omitted] = 1;
  for (Vec3 pole : poles) {
    work.visit();
    const Curve point{0, CurveKind::Line, pole};
    if (detail::exact::line_plane_sign(fence, point, 0) != 0) {
      return {};
    }
  }
  return line;
}

/** Recheck the finite trim after moving a section endpoint onto its original
 * rim. A complete border search and one interior witness prove that the open
 * interval stays inside and meets the boundary only at its named endpoints. */
bool refitted_section_inside_planar_trim(const Curve &section,
                                         const Edge &interval,
                                         const FaceTrim &trim,
                                         const std::array<const IntersectionEvent *, 2> &ends,
                                         double tolerance,
                                         ClipWork &work)
{
  const auto &projection = *trim.projection;
  const auto bounds = bound_trim_curve(section, interval.start, interval.end, work);
  if (!bounds) {
    return false;
  }
  for (const auto &border : trim.borders) {
    const auto box = bound_trim_curve(border.spatial, border.edge.start, border.edge.end, work);
    if (!box) {
      return false;
    }
    std::array<const EdgeIntersectionParameter *, 2> expected{};
    for (int i = 0; i < 2; ++i) {
      for (const auto &attachment : ends[i]->attachments) {
        work.visit();
        if (attachment.edge == border.edge.id) {
          expected[i] = &attachment;
        }
      }
    }
    if (!expected[0] && !expected[1] && disjoint_bounds(*bounds, *box, tolerance)) {
      continue;
    }
    std::array<bool, 2> seen{};
    const auto accept = [&](double t, std::optional<double> border_t) {
      for (int i = 0; i < 2; ++i) {
        if (!expected[i] || seen[i] || t != end_parameter(interval, i) ||
            (border_t && *border_t != expected[i]->parameter))
        {
          continue;
        }
        const Vec3 point = ends[i]->position;
        if (!exact_point(section, t, point, work) ||
            !exact_point(border.spatial, expected[i]->parameter, point, work))
        {
          return false;
        }
        seen[i] = true;
        return true;
      }
      return false;
    };
    const auto carrier = border.spatial.kind == CurveKind::Line ?
                             std::optional(border.spatial) :
                             projected_spline_line(border.spatial, projection, work);
    if (carrier) {
      Surface fence;
      fence.origin = carrier->origin;
      fence.u = carrier->u;
      fence.v[projection.omitted] = 1;
      const auto roots = detail::intersect_spline_plane_with_work(
          section, interval, fence, {0, work.visits, work.coefficients},
          work.charge_root_work ? &work.predicates : nullptr);
      work.visits -= roots.visited;
      work.coefficients -= roots.coefficient_updates;
      if (roots.status != SplinePlaneStatus::Complete ||
          roots.intersection.state == EdgePlaneState::Coincident)
      {
        return false;
      }
      for (const auto &root : roots.roots) {
        if (root.lower == root.upper && accept(root.parameter, std::nullopt)) {
          continue;
        }
        // A root on the line extension outside the finite rim is harmless.
        const auto root_box = bound_trim_curve(section, root.lower, root.upper, work);
        if (!root_box || !disjoint_bounds(*root_box, *box, tolerance)) {
          return false;
        }
      }
    }
    else {
      const auto roots = spline_graph_crossings(
          section, interval, border.spatial, border.edge, projection, work, true);
      if (!roots) {
        if (!spline_trims_clear(section, interval, border.spatial, border.edge, tolerance, work)) {
          return false;
        }
      }
      else {
        for (const auto &[s, t] : *roots) {
          if (!accept(s, t)) {
            return false;
          }
        }
      }
    }
    if (seen[0] != bool(expected[0]) || seen[1] != bool(expected[1])) {
      return false;
    }
  }
  const double middle = std::midpoint(interval.start, interval.end);
  const auto sample = bound_trim_curve(section, middle, middle, work);
  if (!sample || !work.predicates) {
    return false;
  }
  const Vec3 low = projection.project(sample->min), high = projection.project(sample->max);
  const auto classification = trim.classifier.classify_enclosure(
      {low.x, low.y}, {high.x, high.y}, work.predicates);
  work.predicates -= classification.visited;
  return classification.status == UVArrangementStatus::Success && classification.inside;
}

struct SplineCutSource {
  const Surface *support = nullptr;
  const Curve *map = nullptr;
};

/** Prove that an existing endpoint is shared in both source charts, then
 * account for every possible contact with the straight spline's carrier.
 * A rounded spatial crossing is admissible only in that endpoint's
 * construction neighborhood, and can account for that endpoint just once. */
bool planar_straight_spline_junction(const Model &model,
                                    const Surface &plane,
                                    const Edge &curved_edge,
                                    const Curve &curved,
                                    const Edge &straight_edge,
                                    const Curve &straight,
                                    SplineCutSource curved_source,
                                    SplineCutSource straight_source,
                                    double tolerance,
                                    ClipWork &work)
{
  if (!curved_source.support || !curved_source.map || !straight_source.support ||
      !straight_source.map || curved.spline->degree > detail::max_exact_spline_degree ||
      std::find_first_of(curved_edge.vertices.begin(),
                         curved_edge.vertices.end(),
                         straight_edge.vertices.begin(),
                         straight_edge.vertices.end()) == curved_edge.vertices.end())
  {
    return false;
  }
  const PlaneProjection projection = plane_projection(plane);
  const auto carrier = projected_spline_line(straight, projection, work);
  if (!carrier) {
    return false;
  }
  struct Endpoint {
    Id vertex;
    double parameter;
    Vec3 position;
  };
  std::vector<Endpoint> endpoints;
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(plane, visit);
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < 2; ++j) {
      const Id id = curved_edge.vertices[i];
      if (id != straight_edge.vertices[j]) {
        continue;
      }
      const double a = end_parameter(curved_edge, i), b = end_parameter(straight_edge, j);
      const Vec3 uv_a = evaluate(*curved_source.map, a), uv_b = evaluate(*straight_source.map, b);
      if (!exact_point(*curved_source.map, a, uv_a, work) ||
          !exact_point(*straight_source.map, b, uv_b, work))
      {
        return false;
      }
      const auto p = detail::exact_spline_chart_point(*curved_source.support->spline, uv_a, visit);
      const auto q = detail::exact_spline_chart_point(*straight_source.support->spline, uv_b, visit);
      const Vec3 stored = vertex(model, id)->position;
      if (!p || !q || height(*p).back() != 0) {
        return false;
      }
      for (int axis = 0; axis < 3; ++axis) {
        if (coordinate_difference((*p)[axis], (*p)[3], (*q)[axis], (*q)[3], work).back() != 0 ||
            detail::exact::rounded_ratio((*p)[axis], (*p)[3]) != stored[axis])
        {
          return false;
        }
      }
      if (!within_vertex_rounding(evaluate(curved, a), stored, work) ||
          !within_vertex_rounding(evaluate(straight, b), stored, work) ||
          !curve_interval_near_vertex(curved, a, a, stored, tolerance, work) ||
          !curve_interval_near_vertex(straight, b, b, stored, tolerance, work))
      {
        return false;
      }
      endpoints.push_back({id, a, stored});
    }
  }
  Surface fence;
  fence.origin = carrier->origin;
  fence.u = carrier->u;
  fence.v[projection.omitted] = 1;
  const auto query = [&](bool nearest) {
    return detail::intersect_spline_plane_with_work(
        curved, curved_edge, fence, {nearest ? tolerance : 0, 65536, 4194304, nearest},
        &work.predicates, nearest);
  };
  auto roots = query(false);
  if (roots.status == SplinePlaneStatus::Unresolved && work.predicates > 1) {
    roots = query(true);
  }
  if (roots.status != SplinePlaneStatus::Complete ||
      roots.intersection.state == EdgePlaneState::Coincident)
  {
    return false;
  }
  const auto bounds = bound_trim_curve(straight, straight_edge.start, straight_edge.end, work);
  if (!bounds) {
    return false;
  }
  const SurfaceBounds projected{projection.project(bounds->min), projection.project(bounds->max)};
  std::set<Id> accounted;
  for (const auto &root : roots.roots) {
    const auto root_bounds = bound_trim_curve(curved, root.lower, root.upper, work);
    if (root_bounds &&
        disjoint_bounds(projected,
                        {projection.project(root_bounds->min), projection.project(root_bounds->max)},
                        tolerance))
    {
      continue;
    }
    if (root.tangent) {
      return false;
    }
    Id joint = 0;
    for (const Endpoint &endpoint : endpoints) {
      if (curve_interval_near_vertex(curved,
                                     std::min(endpoint.parameter, root.lower),
                                     std::max(endpoint.parameter, root.upper),
                                     endpoint.position, tolerance, work))
      {
        if (joint) {
          return false;
        }
        joint = endpoint.vertex;
      }
    }
    if (!joint || !accounted.insert(joint).second) {
      return false;
    }
  }
  return true;
}

/* A planar projection contains every possible spatial contact. When the
 * projected root search accounts for each contact at an existing shared
 * endpoint, the cut graph already has all of the necessary vertices. */
bool planar_spline_endpoints_clear(const Model &model,
                                  const Surface &plane,
                                  const Edge &first_edge,
                                  const Curve &first,
                                  const Edge &second_edge,
                                  const Curve &second,
                                  ClipWork &work)
{
  if (std::find_first_of(first_edge.vertices.begin(), first_edge.vertices.end(),
                         second_edge.vertices.begin(), second_edge.vertices.end()) ==
      first_edge.vertices.end())
    return false;

  const auto roots = spline_graph_crossings(first, first_edge, second, second_edge,
                                           plane_projection(plane), work,
                                           /*report_single_endpoint=*/true);
  if (!roots || roots->empty()) return false;
  return std::all_of(roots->begin(), roots->end(), [&](const auto &root) {
    const Id joint = vertex_at_trim_end(first_edge, root[0]);
    if (!joint || joint != vertex_at_trim_end(second_edge, root[1])) return false;
    const Vertex *point = vertex(model, joint);
    return point && exact_point(first, root[0], point->position, work) &&
           exact_point(second, root[1], point->position, work);
  });
}

bool projected_planar_spline_interiors_clear(const Surface &plane,
                                              const Edge &a,
                                              const Curve &first,
                                              const Edge &b,
                                              const Curve &second,
                                              ClipWork &work)
{
  if (std::find_first_of(a.vertices.begin(), a.vertices.end(),
                         b.vertices.begin(), b.vertices.end()) == a.vertices.end())
  {
    return false;
  }
  const auto projection = detail::planar_projection(plane);
  if (!projection) {
    return false;
  }
  size_t used = 0;
  Curve first_map, second_map;
  const bool mapped = detail::project_planar_arc(
                          first, plane, *projection, first_map, used, work.predicates) &&
                      detail::project_planar_arc(
                          second, plane, *projection, second_map, used, work.predicates);
  work.visit(used);
  return mapped && detail::fitted_uv_interiors_separate(
                       first_map, a, second_map, b, work.predicates);
}

bool native_planar_spline_joins_clear(const Model &model,
                                     const Surface &plane,
                                     const Edge &first,
                                     const Curve &a,
                                     const Edge &second,
                                     const Curve &b,
                                     double tolerance,
                                     ClipWork &work)
{
  if (a.kind != CurveKind::BSpline || b.kind != CurveKind::BSpline || !a.spline || !b.spline) {
    return false;
  }
  struct Junction {
    Id vertex;
    std::array<double, 2> parameters;
    std::array<std::array<double, 2>, 2> brackets{};
  };
  const std::array edges{&first, &second};
  const std::array curves{&a, &b};
  std::array<std::array<double, 2>, 2> ranges;
  for (int side = 0; side < 2; ++side) {
    const auto [low, high] = std::minmax(edges[side]->start, edges[side]->end);
    ranges[side] = {low, high};
  }
  std::vector<Junction> junctions;
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < 2; ++j) {
      if (first.vertices[i] != second.vertices[j]) {
        continue;
      }
      Junction join{first.vertices[i],
                    {i ? first.end : first.start, j ? second.end : second.start}};
      for (int side = 0; side < 2; ++side) {
        const auto domain = spline_domain(*curves[side]->spline);
        if (!domain) {
          return false;
        }
        const double t = join.parameters[side];
        const double margin = 512 * std::numeric_limits<double>::epsilon() *
                              std::max(1., std::abs(t));
        const std::array bounds{std::max(domain->min, t - margin),
                                std::min(domain->max, t + margin)};
        join.brackets[side] = bounds;
        ranges[side][0] = std::min(ranges[side][0], bounds[0]);
        ranges[side][1] = std::max(ranges[side][1], bounds[1]);
      }
      junctions.push_back(join);
    }
  }
  const auto projection = detail::planar_projection(plane);
  if (junctions.empty() || !projection || junctions.size() > 2) {
    return false;
  }
  std::array<Curve, 2> mapped;
  for (int side = 0; side < 2; ++side) {
    size_t visits = 0;
    const bool projected = detail::project_planar_arc(
        *curves[side], plane, *projection, mapped[side], visits, work.predicates);
    work.visit(visits);
    if (!projected) {
      return false;
    }
  }
  const Surface lifted = detail::lift_projected_spline_rim(mapped[1]);
  const size_t budget = std::min(work.predicates, size_t(4096));
  size_t remaining = budget;
  const auto roots = bound_curve_surface_roots(
      mapped[0], ranges[0], {lifted, {{ranges[1][0], 0}, {ranges[1][1], 1}}}, remaining);
  work.visit(budget - remaining);
  if (!roots || roots->size() > junctions.size()) {
    return false;
  }
  std::set<Id> matched;
  for (const auto &root : *roots) {
    const std::array brackets{root.parameter, std::array{root.chart.min[0], root.chart.max[0]}};
    Id found = 0;
    for (const Junction &join : junctions) {
      const Vec3 point = vertex(model, join.vertex)->position;
      bool candidate = true;
      for (int side = 0; side < 2 && candidate; ++side) {
        const auto &range = brackets[side];
        candidate = join.brackets[side][0] <= range[0] && range[1] <= join.brackets[side][1] &&
                    curve_interval_near_vertex(*curves[side],
                                               std::min(range[0], join.parameters[side]),
                                               std::max(range[1], join.parameters[side]),
                                               point, tolerance / 16, work);
      }
      if (candidate) {
        if (found) {
          return false;
        }
        found = join.vertex;
      }
    }
    if (!found || !matched.insert(found).second) {
      return false;
    }
  }
  return true;
}

bool rounded_spline_line_endpoint(const Curve &spline,
                                  double spline_t,
                                  const Curve &line,
                                  double line_t,
                                  Vec3 vertex_position,
                                  double tolerance,
                                  ClipWork &work)
{
  int reference_axis = 0;
  for (int axis = 1; axis < 3; ++axis) {
    if (std::abs(line.u[axis]) > std::abs(line.u[reference_axis])) {
      reference_axis = axis;
    }
  }
  const double direction = line.u[reference_axis];
  if (direction == 0) return false;

  const auto homogeneous = exact_spline_position(*spline.spline, spline_t, work);
  std::array<Expansion, 3> relative;
  Vec3 rounded_position;
  for (int axis = 0; axis < 3; ++axis) {
    work.visit();
    const auto coordinate = detail::exact::rounded_ratio(homogeneous[axis], homogeneous[3]);
    if (!coordinate) {
      return false;
    }
    rounded_position[axis] = *coordinate;
    relative[axis] = homogeneous[axis];
    if (!detail::exact::accumulate_scaled(relative[axis], homogeneous[3], -line.origin[axis])) {
      return false;
    }
  }
  const Expansion &numerator = relative[reference_axis];
  for (int axis = 0; axis < 3; ++axis) {
    if (axis == reference_axis) continue;
    work.visit();
    Expansion difference;
    if (!detail::exact::accumulate_scaled(difference, relative[axis], direction) ||
        !detail::exact::accumulate_scaled(difference, numerator, -line.u[axis]) ||
        difference.back() != 0)
    {
      return false;
    }
  }
  work.visit();
  Expansion denominator;
  if (!detail::exact::accumulate_scaled(denominator, homogeneous[3], direction)) {
    return false;
  }
  const auto parameter = detail::exact::rounded_ratio(numerator, denominator);
  if (!parameter) {
    return false;
  }
  if (*parameter == line_t && rounded_position == vertex_position &&
      exact_point(line, line_t, vertex_position, work))
  {
    // The contact rounds to the stored endpoint. Bound its entire cell.
    const long double width = std::max(
        (long double)line_t - std::nextafter(line_t, -INFINITY),
        (long double)std::nextafter(line_t, INFINITY) - line_t);
    const long double extent = std::nextafter(width * std::abs(direction),
                                              std::numeric_limits<long double>::infinity());
    return extent <= (long double)tolerance / 4;
  }
  // The exact spline endpoint lies on the same line. The cuts already name
  // one vertex, though their independent fits can round its position and
  // parameter differently. Bound both representations at that vertex.
  if (!within_vertex_rounding(rounded_position, vertex_position, work) ||
      !within_coordinate_rounding(*parameter, line_t))
  {
    return false;
  }
  const double low = std::nextafter(std::min(*parameter, line_t), -INFINITY);
  const double high = std::nextafter(std::max(*parameter, line_t), INFINITY);
  return curve_interval_near_vertex(
             spline, spline_t, spline_t, vertex_position, tolerance / 16, work) &&
         curve_interval_near_vertex(line, low, high, vertex_position, tolerance / 16, work);
}

bool shared_straight_endpoint(const Model &model,
                               const Surface &support,
                               const Edge &spline_edge,
                               const Curve &spline,
                               const Edge &line_edge,
                               const Curve &line,
                               double tolerance,
                               ClipWork &work)
{
  if (spline.kind != CurveKind::BSpline || spline.spline->degree > detail::max_exact_spline_degree) {
    return false;
  }
  std::optional<std::pair<int, int>> shared;
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < 2; ++j) {
      if (spline_edge.vertices[i] != line_edge.vertices[j]) continue;
      if (shared) return false;
      shared = {i, j};
    }
  }
  if (!shared) return false;

  const auto [i, j] = *shared;
  const Vec3 stored = vertex(model, spline_edge.vertices[i])->position;
  const double a = end_parameter(spline_edge, i), b = end_parameter(line_edge, j);
  if (!curve_interval_near_vertex(spline, a, a, stored, tolerance, work) ||
      !curve_interval_near_vertex(line, b, b, stored, tolerance, work))
    return false;

  const PlaneProjection projection = plane_projection(support);
  const auto carrier = projected_spline_line(spline, projection, work);
  if (!carrier) {
    return false;
  }
  // Transverse lines can have only one projected contact.
  const auto reaches = [&](const Curve &one, const Curve &other) {
    Surface fence;
    fence.origin = other.origin;
    fence.u = other.u;
    fence.v[projection.omitted] = 1;
    const auto root = detail::isolate_line_plane_root(fence, one, [&]() { work.visit(); });
    return root &&
           curve_interval_near_vertex(one, root->lower, root->upper, stored, tolerance, work);
  };
  return reaches(*carrier, line) && reaches(line, *carrier);
}

bool spline_line_clear(const Model &model, const Surface &support,
                       const Edge &spline_edge, const Curve &spline,
                       const Edge &line_edge, const Curve &line, const Surface *opposite_plane,
                       double tolerance, ClipWork &work)
{
  if (shared_straight_endpoint(model, support, spline_edge, spline, line_edge, line,
                               tolerance, work))
    return true;
  // A plane containing the complete line provides a conservative search:
  // every line contact must occur among these original spline roots.
  Surface cutting;
  cutting.origin = line.origin;
  cutting.u = line.u;
  cutting.v = cross(support.u,support.v);
  const auto query = [&](bool nearest) {
    require(work.predicates > 1, "Spline cut junction root budget exhausted");
    return detail::intersect_spline_plane_with_work(
        spline, spline_edge, cutting, {nearest ? tolerance : 0, 65536, 4194304, nearest},
        &work.predicates, nearest);
  };
  auto roots = query(false);
  if (roots.status == SplinePlaneStatus::Unresolved &&
      std::find_first_of(spline_edge.vertices.begin(), spline_edge.vertices.end(),
                         line_edge.vertices.begin(), line_edge.vertices.end()) !=
          spline_edge.vertices.end())
  {
    roots = query(true);
  }
  if (roots.status != SplinePlaneStatus::Complete ||
      roots.intersection.state == EdgePlaneState::Coincident)
  {
    // The caller can still prove separation in the two verified face maps.
    return false;
  }
  const auto line_bounds = bound_trim_curve(line, line_edge.start, line_edge.end, work);
  require(bool(line_bounds), "Spline cut junction could not bound the line trim");
  std::set<Id> used_endpoints;
  for (const auto &root : roots.roots) {
    Id shared = 0;
    for (int i = 0; i < 2; ++i) {
      const double spline_t = end_parameter(spline_edge, i);
      const Id id = spline_edge.vertices[i];
      for (int j = 0; j < 2; ++j) {
        if (id != line_edge.vertices[j])
          continue;
        const Vec3 position = vertex(model,id)->position;
        const double line_t = end_parameter(line_edge,j);
        // The fitted line can shift the auxiliary plane root. Use the original
        // opposite plane to certify the shared vertex, and bound the entire
        // shift in world space on the same spline span.
        const auto recover_rounded_endpoint = [&]() {
          if (!opposite_plane || root.tangent) return false;
          const auto &knots = spline.spline->knots;
          for (const auto &[lo, hi] : {std::pair{std::nextafter(spline_t, -INFINITY), spline_t},
                                       std::pair{spline_t, std::nextafter(spline_t, INFINITY)}}) {
            const double lower = std::min(lo, root.lower), upper = std::max(hi, root.upper);
            const auto next = std::upper_bound(knots.begin(), knots.end(), lower);
            if (next == knots.end() || upper > *next ||
                !curve_interval_near_vertex(spline, lower, upper, position, tolerance, work))
              continue;
            // An affine height on the bracket is affine on this entire span.
            // It can have just one crossing of the original plane here.
            const auto point = detail::canonical_affine_spline_plane_root(
                spline, *opposite_plane, {spline_t, lo, hi, false}, tolerance, work.predicates);
            if (point == position &&
                curve_interval_near_vertex(line, line_t, line_t, position, tolerance, work))
              return true;
          }
          return false;
        };
        const bool at_spline_endpoint = root.parameter == spline_t;
        const bool line_exact = at_spline_endpoint && exact_point(line,line_t,position,work);
        if (root.lower == root.upper && at_spline_endpoint) {
          if ((line_exact && exact_point(spline,root.parameter,position,work)) ||
              rounded_spline_line_endpoint(spline,root.parameter,line,line_t,position,
                                           tolerance,work))
            shared = id;
        }
        else if (line_exact && !root.tangent &&
                 std::nextafter(root.lower, INFINITY) == root.upper)
        {
          // The saved edge may start at the rounded parameter of its
          // original cut. Verify the existing point and enclose the entire
          // root bracket before reusing the junction.
          const auto h = exact_spline_position(*spline.spline, root.parameter, work);
          const auto box = bound_trim_curve(spline, root.lower, root.upper, work);
          bool matches = bool(box);
          for (int axis = 0; matches && axis < 3; ++axis) {
            work.visit();
            matches = detail::exact::rounded_ratio(h[axis], h[3]) == position[axis] &&
                      std::max((long double)position[axis] - box->min[axis],
                               (long double)box->max[axis] - position[axis]) <=
                          (long double)tolerance / 16;
          }
          if (matches) shared = id;
        }
        if (!shared && recover_rounded_endpoint()) shared = id;
      }
    }
    if (shared && !used_endpoints.insert(shared).second) return false;
    if (!shared) {
      // A root on the plane can lie past the finite line trim. Exclude
      // it only when its whole bracket is separated from that trim.
      const auto bounds = bound_trim_curve(spline, root.lower, root.upper, work);
      if (!bounds || !disjoint_bounds(*bounds, *line_bounds, tolerance)) {
        return false;
      }
    }
  }
  return true;
}

std::optional<Vec3> prove_saved_border_root(const Edge &edge,
                                           const Curve &curve,
                                           const Curve &map,
                                           const Surface &spline,
                                           const Surface &old_plane,
                                           const Surface &cutter,
                                           const IntersectionEvent &authored,
                                           const IntersectionEvent &rounded,
                                           double tolerance,
                                           ClipWork &work)
{
  const int varying = map.u.x == 1 ? 0 : 1;
  if (map.kind != CurveKind::Line || map.u[varying] != 1 || map.u[1 - varying] != 0 ||
      map.u.z != 0 || map.origin[varying] != 0 || map.origin.z != 0 ||
      curve.kind != CurveKind::BSpline || curve.spline->degree > detail::max_exact_spline_degree ||
      spline.spline->u_degree > detail::max_exact_spline_degree ||
      spline.spline->v_degree > detail::max_exact_spline_degree)
  {
    return {};
  }
  const auto &saved = rounded.attachments.front();
  const auto &witness = *saved.rounded_spline_root;
  const double parameter = authored.attachments.front().parameter;
  Edge interval = edge;
  interval.start = std::min(edge.start, edge.end);
  interval.end = std::max(edge.start, edge.end);
  const bool endpoint = authored.vertex &&
      ((parameter == edge.start && authored.vertex == edge.vertices[0]) ||
       (parameter == edge.end && authored.vertex == edge.vertices[1]));
  if (!((endpoint || (interval.start < parameter && parameter < interval.end)) &&
        interval.start < witness.lower && witness.upper < interval.end) ||
      !work.visits || !work.coefficients || !work.predicates)
  {
    return {};
  }

  const auto domain = spline_domain(*spline.spline);
  if (!domain || !detail::spline_trim_in_chart(
                     map, edge, {{(*domain)[0].min, (*domain)[1].min},
                                 {(*domain)[0].max, (*domain)[1].max}}))
  {
    return {};
  }
  const auto query = [&](const Surface &plane) {
    auto result = exact_isoline_border_roots(*spline.spline, map, interval, plane, work);
    work.visits -= result.visited;
    work.coefficients -= result.coefficient_updates;
    return result;
  };
  const auto old = query(old_plane);
  if (old.status != SplinePlaneStatus::Complete || old.intersection.state != EdgePlaneState::Coincident ||
      !work.visits || !work.coefficients)
  {
    return {};
  }
  const auto exact = query(cutter);
  if (exact.status != SplinePlaneStatus::Complete || exact.roots.size() != 1 ||
      exact.roots.front().lower != parameter || exact.roots.front().upper != parameter ||
      exact.roots.front().tangent || !work.visits || !work.coefficients)
  {
    return {};
  }
  const auto stored = detail::intersect_spline_plane_with_work(
      curve, interval, cutter, {tolerance, work.visits, work.coefficients, true}, &work.predicates);
  work.visits -= stored.visited;
  work.coefficients -= stored.coefficient_updates;
  if (stored.status != SplinePlaneStatus::Complete || stored.roots.size() != 1 ||
      stored.roots.front().parameter != saved.parameter || stored.roots.front().lower != witness.lower ||
      stored.roots.front().upper != witness.upper || stored.roots.front().tangent || !work.predicates)
  {
    return {};
  }
  const size_t verification_limit = std::min(work.predicates, size_t(8192));
  const auto correspondence = check_parameter_curve(
      curve, map, spline, edge, tolerance / 4, nullptr, nullptr, verification_limit);
  work.visit(correspondence.visited);
  if (correspondence.status != ParameterCurveStatus::Verified) {
    return {};
  }

  // With one transverse root on each trim, matching endpoint signs prove
  // the same retained side. The complete interval between the two reports
  // must also fit within the construction budget of the authored point.
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(cutter, visit);
  for (double t : {interval.start, interval.end}) {
    if (endpoint && t == parameter) {
      continue;
    }
    const auto point = detail::exact_spline_chart_point(*spline.spline, evaluate(map, t), visit);
    const auto native = height(exact_spline_position(*curve.spline, t, work)).back();
    const auto original = point ? height(*point).back() : 0;
    if (!native || !original || (native > 0) != (original > 0)) {
      return {};
    }
  }
  const auto sample = detail::exact_spline_chart_point(*spline.spline, evaluate(map, parameter), visit);
  if (!sample) {
    return {};
  }
  Vec3 point;
  for (int axis = 0; axis < 3; ++axis) {
    const auto value = detail::exact::rounded_ratio((*sample)[axis], (*sample)[3]);
    if (!value) {
      return {};
    }
    point[axis] = *value;
  }
  if (length(authored.position - point) > tolerance / 16 ||
      length(rounded.position - point) > tolerance / 16 ||
      !curve_interval_near_vertex(curve, std::min(parameter, witness.lower),
                                 std::max(parameter, witness.upper), point, tolerance, work))
  {
    return {};
  }
  return point;
}
struct ReconciledTranslatedRoot {
  Vec3 point;
  double lower, upper;
};

std::optional<ReconciledTranslatedRoot> prove_saved_translated_root(
    const Edge &edge,
    const Curve &curve,
    const Curve &map,
    const Surface &spline,
    const Surface &old_plane,
    const Surface &cutter,
    const IntersectionEvent &authored,
    const IntersectionEvent &rounded,
    double tolerance,
    ClipWork &work);
}  // namespace

bool detail::prove_planar_spline_trim_contact(const Model &source,
                                             const Surface &plane,
                                             const std::array<const Edge *, 2> &edges,
                                             const std::array<const Curve *, 2> &curves,
                                             const std::array<const Curve *, 2> &maps,
                                             double tolerance,
                                             double chart_clearance,
                                             size_t &remaining,
                                             std::optional<IntersectionEvent> &contact)
{
  if (!remaining || (!curves[0]->spline && !curves[1]->spline)) {
    return false;
  }
  ClipWork work{std::min(size_t(65536), remaining), remaining, remaining};
  const bool resolved = [&]() {
    if (curves[0]->spline && curves[1]->spline) {
      const auto [alow, ahigh] = std::minmax(edges[0]->start, edges[0]->end);
      const auto [blow, bhigh] = std::minmax(edges[1]->start, edges[1]->end);
      if (alow < ahigh && blow < bhigh && (ahigh == blow || bhigh == alow)) {
        const double parameter = ahigh == blow ? ahigh : bhigh;
        const Id v = vertex_at_trim_end(*edges[0], parameter);
        if (v && v == vertex_at_trim_end(*edges[1], parameter) &&
            same_curve_coefficients(*curves[0], *curves[1], work.predicates))
        {
          // Positive weights preserve strict control-coordinate order after
          // knot insertion. Each nonempty span is strictly monotone if one
          // coordinate is strictly ordered throughout the original carrier.
          const auto &spline = *curves[0]->spline;
          std::array<bool, 3> ascending{true, true, true}, descending{true, true, true};
          for (size_t i = 1; i < spline.poles.size(); ++i) {
            work.visit();
            for (int axis = 0; axis < 3; ++axis) {
              ascending[axis] &= spline.poles[i - 1][axis] < spline.poles[i][axis];
              descending[axis] &= spline.poles[i - 1][axis] > spline.poles[i][axis];
            }
          }
          const Vec3 position = vertex(source, v)->position;
          if ((std::ranges::any_of(ascending, std::identity{}) ||
               std::ranges::any_of(descending, std::identity{})) &&
              spline_has_exact_plane_incidence(spline, plane, work) &&
              curve_interval_near_vertex(*curves[0], parameter, parameter, position, tolerance, work))
          {
            contact = IntersectionEvent{0, position,
                                        {{edges[0]->id, parameter}, {edges[1]->id, parameter}}};
            return true;
          }
        }
      }
      const Edge &a = *edges[0], &b = *edges[1];
      const Curve &first = *curves[0], &second = *curves[1];
      if (std::find_first_of(a.vertices.begin(), a.vertices.end(),
                             b.vertices.begin(), b.vertices.end()) != a.vertices.end() &&
          (shared_spline_trims_clear(first, a, second, b, work) ||
           projected_planar_spline_interiors_clear(plane, a, first, b, second, work) ||
           planar_spline_endpoints_clear(source, plane, a, first, b, second, work) ||
           native_planar_spline_joins_clear(source, plane, a, first, b, second, tolerance, work)))
      {
        return true;
      }
    }
    else {
      const int spline = curves[0]->spline ? 0 : 1;
      const int line = 1 - spline;
      const auto &a = edges[spline]->vertices;
      const auto &b = edges[line]->vertices;
      if (curves[line]->kind == CurveKind::Line &&
          std::find_first_of(a.begin(), a.end(), b.begin(), b.end()) != a.end())
      {
        // Drop one Cartesian coordinate without rounding either carrier.
        // A transformed UV map could move a second root off the line.
        const auto projection = plane_projection(plane);
        const PlanarProjection axes{projection.axis(0), projection.axis(1)};
        Curve spline_map, line_map;
        size_t visits = 0;
        const bool exact = project_planar_arc(
            *curves[spline], plane, axes, spline_map, visits, work.predicates) &&
            project_planar_arc(*curves[line], plane, axes, line_map, visits, work.predicates);
        work.visit(visits);
        std::array<double, 2> parameters;
        if (exact && represented_line_spline_junction(
                         source, {*edges[spline], std::move(spline_map), *curves[spline]},
                         {*edges[line], std::move(line_map), *curves[line]}, tolerance, work,
                         &parameters))
        {
          const Id v = vertex_at_trim_end(*edges[spline], parameters[0]);
          contact = IntersectionEvent{0, vertex(source, v)->position,
                                      {{edges[spline]->id, parameters[0]},
                                       {edges[line]->id, parameters[1]}}};
          return true;
        }
      }
    }
    return spline_trims_clear(*maps[0], *edges[0], *maps[1], *edges[1], chart_clearance, work);
  }();
  remaining = work.predicates;
  return resolved;
}

namespace {
bool spline_trim_in_chart_with_work(const Curve &map,
                                    const Edge &edge,
                                    const SurfaceDomain &chart,
                                    ClipWork &work)
{
  for (int axis = 0; axis < 2; ++axis) {
    if (!std::isfinite(chart.min[axis]) || !std::isfinite(chart.max[axis]) ||
        chart.min[axis] >= chart.max[axis]) return false;
  }
  if (map.kind == CurveKind::BSpline) {
    if (!map.spline) return false;
    const auto &spline = *map.spline;
    const auto domain = spline_domain(spline);
    const auto [low, high] = std::minmax(edge.start, edge.end);
    if (!domain || !(domain->min <= low && low < high && high <= domain->max)) return false;
    const auto in_chart = [&](Vec3 p) {
      return chart.min[0] <= p.x && p.x <= chart.max[0] &&
             chart.min[1] <= p.y && p.y <= chart.max[1];
    };
    // The whole control hull proves containment at any supported degree.
    // Restricting a span with outside poles uses the bounded exact blossom.
    if (std::all_of(spline.poles.begin(), spline.poles.end(), in_chart)) return true;
    if (spline.degree > detail::max_exact_spline_degree) return false;
    auto knot = std::upper_bound(spline.knots.begin() + spline.degree,
                                 spline.knots.begin() + spline.poles.size() + 1, low);
    double start = low;
    while (start < high) {
      work.visit();
      const double stop = std::min(high, *knot);
      const auto span = homogeneous_bernstein_span(spline, start, stop, work);
      for (int i = 0; i <= spline.degree; ++i) {
        const auto &point = span[i];
        for (int axis = 0; axis < 2; ++axis) {
          auto a = point[axis], b = point[axis];
          work.visit(2);
          if (!detail::exact::accumulate_scaled(a, point[3], -chart.min[axis]) ||
              !detail::exact::accumulate_scaled(b, point[3], -chart.max[axis]) ||
              a.back() < 0 || b.back() > 0)
          {
            return false;
          }
        }
      }
      start = stop;
      knot = std::upper_bound(knot, spline.knots.begin() + spline.poles.size() + 1, start);
    }
    return true;
  }
  if (map.kind != CurveKind::Line) return false;
  for (int axis = 0; axis < 2; ++axis) {
    for (double t : {edge.start,edge.end}) {
      const auto low = product_sum_sign({{map.origin[axis]},{map.u[axis],t},{-chart.min[axis]}});
      const auto high = product_sum_sign({{map.origin[axis]},{map.u[axis],t},{-chart.max[axis]}});
      if (!low || !high || *low < 0 || *high > 0) return false;
    }
  }
  return true;
}
}  // namespace

bool detail::spline_trim_in_chart(const Curve &map, const Edge &edge, const SurfaceDomain &chart)
try {
  ClipWork work{0, 0, 65536};
  return spline_trim_in_chart_with_work(map, edge, chart, work);
}
catch (const std::runtime_error &) {
  return false;
}

void detail::reconcile_saved_spline_corner_roots(const Model &source,
                                                const Face &planar_face,
                                                const Surface &cutter,
                                                const BoundaryPlaneOptions &options,
                                                BoundaryPlaneIntersections &boundary,
                                                size_t &junction_visits)
{
  if (boundary.events.size() < 2 || !cutter.id ||
      boundary.spline_visits >= options.max_spline_visits ||
      boundary.spline_coefficient_updates >= options.max_spline_coefficient_updates ||
      junction_visits >= options.max_junction_visits ||
      (boundary.coincident_edges.empty() &&
       std::none_of(boundary.events.begin(), boundary.events.end(), [](const auto &event) {
         return !event.vertex && event.attachments.size() == 1 &&
                event.attachments.front().rounded_spline_root.has_value();
       })))
  {
    return;
  }
  ClipWork work{options.max_spline_visits - boundary.spline_visits,
                options.max_spline_coefficient_updates - boundary.spline_coefficient_updates,
                options.max_junction_visits - junction_visits, true};
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Vertex> vertices(source.vertices);
  const IdIndex<Curve> curves(source.curves);
  std::set<Id> anchors;
  for (const IntersectionEvent &event : boundary.events) {
    work.visit();
    if (event.vertex && vertices.at(event.vertex)->position == event.position) {
      anchors.insert(event.vertex);
    }
  }
  if (!boundary.coincident_edges.empty() && !anchors.empty()) {
    std::set<Id> section_ends;
    for (Id id : boundary.coincident_edges) {
      work.visit();
      const Edge &rim = *edges.at(id);
      const Curve &carrier = *curves.at(rim.curve);
      if (carrier.kind == CurveKind::Line &&
          detail::exact::line_plane_sign(cutter, carrier, rim.start) == 0 &&
          detail::exact::line_plane_sign(cutter, carrier, rim.end) == 0)
      {
        section_ends.insert(rim.vertices.begin(), rim.vertices.end());
      }
    }
    // Coarse isolation can place a root a few parameters away from a saved
    // corner. Reuse the corner only if the original curve's closest root
    // parameter and represented 3D position are both exactly that endpoint.
    for (IntersectionEvent &event : boundary.events) {
      work.visit();
      if (event.vertex || event.attachments.size() != 1 ||
          event.attachments.front().rounded_spline_root)
      {
        continue;
      }
      auto &hit = event.attachments.front();
      const Edge &rim = *edges.at(hit.edge);
      const Curve &curve = *curves.at(rim.curve);
      if (curve.kind != CurveKind::BSpline) {
        continue;
      }
      for (int end = 0; end < 2; ++end) {
        work.visit();
        const Id id = rim.vertices[end];
        const Vec3 position = vertices.at(id)->position;
        const double parameter = end_parameter(rim, end);
        if (!section_ends.contains(id) || !anchors.contains(id) ||
            length(event.position - position) > options.tolerance.distance / 16 ||
            detail::exact::line_plane_sign(cutter, {0, CurveKind::Line, position}, 0) != 0)
        {
          continue;
        }
        const auto root = detail::intersect_spline_plane_with_work(
            curve, rim, cutter,
            {options.tolerance.distance / 16, std::min(work.visits / 4, size_t(4096)),
             std::min(work.coefficients / 4, size_t(65536)), true},
            &work.predicates, true);
        work.visits -= root.visited;
        work.coefficients -= root.coefficient_updates;
        if (root.status != SplinePlaneStatus::Complete || root.roots.size() != 1 ||
            root.roots.front().parameter != parameter)
        {
          continue;
        }
        const auto &isolated = root.roots.front();
        if (detail::represented_spline_plane_root(curve, cutter, isolated,
                                                  options.tolerance.distance) != position ||
            !curve_interval_near_vertex(curve, isolated.lower, isolated.upper, position,
                                        options.tolerance.distance / 16, work))
        {
          continue;
        }
        event.vertex = id;
        event.position = position;
        hit = {rim.id, parameter};
        break;
      }
    }
  }
  struct Candidate {
    IntersectionEvent *event;
    const Edge *edge;
    int endpoint;
  };
  struct BorderOwners {
    int occurrences = 0;
    bool on_planar_face = false;
    const Surface *spline = nullptr;
    const Curve *map = nullptr;
  };
  std::vector<Candidate> candidates;
  std::map<Id, BorderOwners> owners;
  for (IntersectionEvent &event : boundary.events) {
    work.visit();
    if (event.vertex || event.attachments.size() != 1) {
      continue;
    }
    const auto &hit = event.attachments.front();
    if (!hit.rounded_spline_root || hit.rounded_spline_root->plane != cutter.id) {
      continue;
    }
    const Edge &border = *edges.at(hit.edge);
    for (int end = 0; end < 2; ++end) {
      const Id id = border.vertices[end];
      // The position only selects a candidate. The original support and
      // the complete trim root sets decide whether the two reports agree.
      if (anchors.contains(id) && vertices.at(id)->position == event.position) {
        candidates.push_back({&event, &border, end});
        owners.try_emplace(border.id);
      }
    }
  }
  if (!candidates.empty()) {
    const IdIndex<Surface> surfaces(source.surfaces);
    for (const Face &face : source.faces) {
      const auto collect = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          work.visit();
          const auto found = owners.find(use.edge);
          if (found == owners.end()) {
            continue;
          }
          BorderOwners &border = found->second;
          ++border.occurrences;
          border.on_planar_face |= face.id == planar_face.id;
          const Surface *support = surfaces.at(face.surface);
          if (support->kind == SurfaceKind::BSpline) {
            border.spline = support;
            border.map = use.parameter_curve.get();
          }
        }
      };
      collect(face.outer);
      for (const auto &hole : face.holes) {
        collect(hole);
      }
    }
    const Surface &wall = *surfaces.at(planar_face.surface);
    for (const Candidate &candidate : candidates) {
      work.visit();
      IntersectionEvent &event = *candidate.event;
      const Edge &edge = *candidate.edge;
      const BorderOwners &border = owners.at(edge.id);
      if (event.vertex || border.occurrences != 2 || !border.on_planar_face || !border.map) {
        continue;
      }
      const Id id = edge.vertices[candidate.endpoint];
      const auto position = vertices.at(id)->position;
      const IntersectionEvent authored{
          event.id, position, {{edge.id, end_parameter(edge, candidate.endpoint)}}, id};
      const auto point = prove_saved_border_root(edge, *curves.at(edge.curve), *border.map,
                                                 *border.spline, wall, cutter, authored, event,
                                                 options.tolerance.distance, work);
      if (point == position) {
        // Both reports now reference the existing topological corner.
        event.vertex = id;
        event.attachments.front() = authored.attachments.front();
      }
    }
  }
  boundary.spline_visits = options.max_spline_visits - work.visits;
  boundary.spline_coefficient_updates = options.max_spline_coefficient_updates - work.coefficients;
  junction_visits = options.max_junction_visits - work.predicates;
}

void detail::reconcile_saved_spline_border_roots(const Model &source,
                                                std::vector<IntersectionEvent> &events,
                                                std::span<const std::array<Id, 2>> supports,
                                                BoundaryPlaneOptions &remaining)
{
  if (!remaining.max_spline_visits || !remaining.max_spline_coefficient_updates ||
      !remaining.max_junction_visits)
  {
    return;
  }
  ClipWork work{remaining.max_spline_visits, remaining.max_spline_coefficient_updates,
                remaining.max_junction_visits, true};
  const IdIndex<Surface> surfaces(source.surfaces);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  using BorderPlane = std::pair<Id, Id>;
  std::map<BorderPlane, std::vector<size_t>> reports;
  std::set<Id> rounded_edges;
  for (size_t i = 0; i < events.size(); ++i) {
    work.visit();
    const auto &event = events[i];
    if (event.vertex || event.attachments.size() != 1) {
      continue;
    }
    const auto &hit = event.attachments.front();
    if (hit.rounded_spline_root) {
      const Id plane = hit.rounded_spline_root->plane;
      if (std::find(supports[i].begin(), supports[i].end(), plane) != supports[i].end() &&
          surfaces.at(supports[i][0])->kind == SurfaceKind::Plane &&
          surfaces.at(supports[i][1])->kind == SurfaceKind::Plane)
      {
        reports[{hit.edge, plane}].push_back(i);
        rounded_edges.insert(hit.edge);
      }
    }
    else if (!hit.rounded_line_point &&
             surfaces.at(supports[i][0])->kind == SurfaceKind::Plane &&
             surfaces.at(supports[i][1])->kind == SurfaceKind::Plane &&
             curves.at(edges.at(hit.edge)->curve)->kind == CurveKind::BSpline)
    {
      // Planar clipping can also report a saved spline split directly.
      // Only the plane paired with a spline report remains a candidate.
      for (Id plane : supports[i]) {
        reports[{hit.edge, plane}].push_back(i);
      }
      rounded_edges.insert(hit.edge);
    }
  }
  if (!reports.empty()) {
    for (size_t i = 0; i < events.size(); ++i) {
      work.visit();
      const auto &event = events[i];
      if (event.vertex || event.attachments.size() != 1) {
        continue;
      }
      const auto &hit = event.attachments.front();
      if (!rounded_edges.contains(hit.edge) || hit.rounded_spline_root || hit.rounded_line_point) {
        continue;
      }
      const Surface *a = surfaces.at(supports[i][0]);
      const Surface *b = surfaces.at(supports[i][1]);
      if (a->kind == SurfaceKind::BSpline) {
        std::swap(a, b);
      }
      if (a->kind == SurfaceKind::Plane && b->kind == SurfaceKind::BSpline) {
        if (const auto found = reports.find({hit.edge, a->id}); found != reports.end()) {
          found->second.push_back(i);
        }
      }
    }
  }
  std::erase_if(reports, [](const auto &entry) { return entry.second.size() != 2; });
  if (!reports.empty()) {
    // Require an actual shared border with exactly one occurrence for each
    // owner. Neither the stored curve type nor proximity establishes this.
    struct Owner {
      Id support;
      const Coedge *use;
    };
    std::map<Id, std::vector<Owner>> owners;
    for (const auto &[key, joint] : reports) {
      owners.try_emplace(key.first);
    }
    for (const Face &face : source.faces) {
      const auto collect = [&](const auto &loop) {
        for (const Coedge &use : loop) {
          work.visit();
          if (const auto found = owners.find(use.edge); found != owners.end()) {
            found->second.push_back({face.surface, &use});
          }
        }
      };
      collect(face.outer);
      for (const auto &hole : face.holes) {
        collect(hole);
      }
    }
    std::multimap<std::pair<Id, double>, size_t> splits;
    for (size_t i = 0; i < events.size(); ++i) {
      for (const auto &hit : events[i].attachments) {
        work.visit();
        if (owners.contains(hit.edge)) {
          splits.emplace(std::pair{hit.edge, hit.parameter}, i);
        }
      }
    }
    const double tolerance = remaining.tolerance.distance;
    for (const auto &[key, joint] : reports) {
      work.visit();
      const auto [border, plane] = key;
      const auto [discovered, mapped] = std::pair{joint[0], joint[1]};
      auto &rounded = events[discovered];
      auto &authored = events[mapped];
      const auto &bracket = rounded.attachments.front().rounded_spline_root;
      if (authored.attachments.front().rounded_spline_root) {
        continue;
      }
      const Id old_plane = supports[discovered][supports[discovered][0] == plane ? 1 : 0];
      const Id spline = supports[mapped][supports[mapped][0] == plane ? 1 : 0];
      const auto &incident = owners.at(border);
      if (incident.size() != 2 || old_plane == plane) {
        continue;
      }
      const Owner &spline_owner = incident[incident[0].support == spline ? 0 : 1];
      const Owner &plane_owner = incident[incident[0].support == spline ? 1 : 0];
      if (spline_owner.support != spline || plane_owner.support != old_plane ||
          !spline_owner.use->parameter_curve)
      {
        continue;
      }
      const Edge &edge = *edges.at(border);
      const Curve &curve = *curves.at(edge.curve), &map = *spline_owner.use->parameter_curve;
      const Surface &source_spline = *surfaces.at(spline);
      const Surface &source_plane = *surfaces.at(old_plane);
      const Surface &cutter = *surfaces.at(plane);
      const double t = authored.attachments.front().parameter;
      std::optional<Vec3> point;
      double lo, hi;
      if (map.kind == CurveKind::BSpline) {
        const auto proof = prove_saved_translated_root(
            edge, curve, map, source_spline, source_plane, cutter, authored, rounded, tolerance, work);
        if (!proof) continue;
        point = proof->point;
        lo = proof->lower;
        hi = proof->upper;
      }
      else if (bracket) {
        point = prove_saved_border_root(
            edge, curve, map, source_spline, source_plane, cutter, authored, rounded, tolerance, work);
        lo = std::min(t, bracket->lower);
        hi = std::max(t, bracket->upper);
      }
      else {
        continue;
      }
      if (point) {
        const auto first = splits.lower_bound({border, lo}), last = splits.upper_bound({border, hi});
        if (std::any_of(first, last, [&](const auto &split) {
              work.visit();
              return split.second != discovered && split.second != mapped;
            }))
        {
          continue;
        }
        // Leave the cut parameters alone. They still belong to their
        // respective generated curves. Only the shared source split changes.
        rounded.attachments.front() = authored.attachments.front();
        authored.position = rounded.position = *point;
      }
    }
  }
  remaining.max_spline_visits = work.visits;
  remaining.max_spline_coefficient_updates = work.coefficients;
  remaining.max_junction_visits = work.predicates;
}

PlanarCutCrossings detail::discover_spline_planar_cut_crossings(
    const IntersectionGraphResult &graph, PlanarCutCrossingOptions policy)
{
  PlanarCutCrossings result;
  try {
    struct Use {
      Id cut;
      const Edge *edge;
      const Curve *spatial, *map;
      const Surface *opposite_plane;
      SplineCutSource source;
      bool native_boundary;
      SurfaceBounds bounds;
    };
    const size_t budget = policy.max_junction_visits;
    ClipWork work{budget, budget, budget, true};
    const Model &model = graph.model;
    const IdIndex<Edge> edges(model.edges);
    const IdIndex<Curve> curves(model.curves);
    const IdIndex<Face> faces(model.faces);
    const IdIndex<Surface> surfaces(model.surfaces);
    std::map<Id,std::vector<Use>> incident;
    IntersectionGraphResult planar;
    bool has_conics = false;
    bool has_analytic_quadric = false;
    for (const auto &cut : graph.cuts) {
      work.visit();
      const Edge &e = *edges.at(cut.edge);
      const Curve &c = *curves.at(e.curve);
      require(c.kind == CurveKind::Line || c.kind == CurveKind::BSpline ||
                  c.kind == CurveKind::Conic,
              "Spline junction proof needs line, conic or spline cuts");
      has_conics |= c.kind == CurveKind::Conic;
      const auto bounds = bound_curve(c,e.start,e.end);
      require(bool(bounds),"Spline junction cut could not be bounded");
      const bool native_boundary = std::ranges::any_of(
          cut.uses, &IntersectionFaceArc::source_boundary);
      for (const auto &arc : cut.uses) {
        work.visit();
        const Surface &s = *surfaces.at(faces.at(arc.face)->surface);
        const bool quadric_chart = s.kind == SurfaceKind::Cylinder || s.kind == SurfaceKind::Sphere;
        const bool curved_chart = s.kind == SurfaceKind::BSpline || s.kind == SurfaceKind::Cone ||
                                  quadric_chart;
        has_analytic_quadric |= quadric_chart && c.kind != CurveKind::BSpline;
        require(arc.use.parameter_curve &&
                    (s.kind == SurfaceKind::Plane ||
                     (curved_chart &&
                      (arc.use.parameter_curve->kind == CurveKind::Line ||
                       arc.use.parameter_curve->kind == CurveKind::BSpline ||
                       (quadric_chart && arc.use.parameter_curve->kind == CurveKind::Conic)))),
                "Spline junction proof needs a supported face chart and native maps");
        const Surface *opposite_plane = nullptr;
        SplineCutSource source;
        if (cut.uses.size() == 2) {
          const auto &other = cut.uses.front().face == arc.face ? cut.uses.back() : cut.uses.front();
          const Surface *candidate = surfaces.at(faces.at(other.face)->surface);
          if (c.kind == CurveKind::Line && candidate->kind == SurfaceKind::Plane) {
            opposite_plane = candidate;
          }
          if (s.kind == SurfaceKind::Plane && c.kind == CurveKind::BSpline &&
              candidate->kind == SurfaceKind::BSpline)
          {
            source = {candidate, other.use.parameter_curve.get()};
          }
        }
        incident[arc.face].push_back(
            {cut.intersection, &e, &c, arc.use.parameter_curve.get(), opposite_plane,
             source, native_boundary, *bounds});
      }
      if (c.kind != CurveKind::BSpline)
        planar.cuts.push_back(cut);
    }
    std::set<std::pair<Id,Id>> checked;
    std::map<std::pair<Id, Id>, std::pair<size_t, size_t>> spline_junctions;
    for (const auto &[id,uses] : incident) {
      const Surface &support = *surfaces.at(faces.at(id)->surface);
      for (size_t i = 0; i < uses.size(); ++i) for (size_t j = i+1; j < uses.size(); ++j) {
        work.visit();
        const Use &a = uses[i], &b = uses[j];
        if (a.spatial->kind != CurveKind::BSpline && b.spatial->kind != CurveKind::BSpline &&
            !(policy.allow_spline_incidence && support.kind == SurfaceKind::BSpline))
          continue;
        const auto pair = std::minmax(a.cut, b.cut);
        const bool first_face = checked.emplace(pair).second;
        require(checked.size() <= policy.max_pairs,"Spline junction pair budget exhausted");
        bool clear = disjoint_bounds(a.bounds,b.bounds,policy.distance_tolerance);
        if (!clear && a.spatial->kind == CurveKind::BSpline && b.spatial->kind == CurveKind::BSpline)
          clear = shared_spline_trims_clear(*a.spatial,*a.edge,*b.spatial,*b.edge,work);
        std::vector<IntersectionEvent> crossings;
        const bool conic = a.spatial->kind == CurveKind::Conic || b.spatial->kind == CurveKind::Conic;
        if (!clear && conic) {
          clear = fitted_uv_interiors_separate(
              *a.map, *a.edge, *b.map, *b.edge, work.predicates);
        }
        if (!clear && !conic && support.kind != SurfaceKind::Plane) {
          const bool ordered = a.cut < b.cut;
          const Use &first = ordered ? a : b, &second = ordered ? b : a;
          const TrimBorder from{*first.edge, *first.map, *first.spatial};
          const TrimBorder to{*second.edge, *second.map, *second.spatial};
          if (a.map->kind == CurveKind::Line && b.map->kind == CurveKind::Line) {
            clear = line_maps_clear(from, to, work);
            if (!clear) {
              if (auto crossing = spline_map_crossing(from, to, work)) {
                crossings.push_back(std::move(*crossing));
              }
            }
          }
          else {
            const bool generator = support.kind == SurfaceKind::Cylinder &&
                                   (a.spatial->kind == CurveKind::Line ||
                                    b.spatial->kind == CurveKind::Line);
            clear = (generator && fitted_uv_interiors_separate(
                                      *first.map, *first.edge, *second.map, *second.edge,
                                      work.predicates)) ||
                    spline_chart_junctions(
                        model, from, to, policy.distance_tolerance, work, crossings);
            if (!clear && crossings.empty()) {
              clear = fitted_uv_interiors_separate(
                  *first.map, *first.edge, *second.map, *second.edge, work.predicates);
            }
          }
        }
        if (!clear && !conic && support.kind == SurfaceKind::Plane) {
          const Use &line = a.spatial->kind == CurveKind::Line ? a : b;
          const Use &spline = a.spatial->kind == CurveKind::Line ? b : a;
          if (line.spatial->kind == CurveKind::Line)
            clear = spline_line_clear(model,support,*spline.edge,*spline.spatial,
                                     *line.edge,*line.spatial,line.opposite_plane,
                                     policy.distance_tolerance,work) ||
                    fitted_uv_interiors_separate(
                        *line.map, *line.edge, *spline.map, *spline.edge, work.predicates);
          else
            clear = projected_planar_spline_interiors_clear(
                        support, *a.edge, *a.spatial, *b.edge, *b.spatial, work) ||
                    spline_trims_clear(*a.spatial,*a.edge,*b.spatial,*b.edge,
                                      policy.distance_tolerance,work) ||
                    planar_straight_spline_junction(model, support, *a.edge, *a.spatial,
                                                   *b.edge, *b.spatial, a.source, b.source,
                                                   policy.distance_tolerance, work) ||
                    planar_straight_spline_junction(model, support, *b.edge, *b.spatial,
                                                   *a.edge, *a.spatial, b.source, a.source,
                                                   policy.distance_tolerance, work) ||
                    planar_spline_endpoints_clear(
                        model, support, *a.edge, *a.spatial, *b.edge, *b.spatial, work) ||
                    fitted_uv_interiors_separate(
                        *a.map, *a.edge, *b.map, *b.edge, work.predicates) ||
                    (a.native_boundary && b.native_boundary &&
                     native_planar_spline_joins_clear(model, support, *a.edge, *a.spatial,
                                                     *b.edge, *b.spatial,
                                                     policy.distance_tolerance, work));
        }
        const auto earlier = spline_junctions.find(pair);
        if (earlier != spline_junctions.end()) {
          const auto [start, count] = earlier->second;
          const auto prior = std::span(result.events).subspan(start, count);
          require(std::equal(prior.begin(), prior.end(), crossings.begin(), crossings.end(),
                             [](const auto &a, const auto &b) {
                               return a.position == b.position && a.vertex == b.vertex &&
                                      a.attachments[0].parameter == b.attachments[0].parameter &&
                                      a.attachments[1].parameter == b.attachments[1].parameter;
                             }),
                  "Spline cut junction disagrees on its paired faces");
        }
        else if (!crossings.empty()) {
          require(first_face, "Spline cut junction disagrees on its paired faces");
          require(crossings.size() <= policy.max_events - result.events.size(),
                  "Spline cut junction event budget exhausted");
          spline_junctions.emplace(pair, std::pair{result.events.size(), crossings.size()});
          for (auto &crossing : crossings) {
            crossing.id = Id(result.events.size() + 1);
            result.events.push_back(std::move(crossing));
          }
        }
        else {
          if (!clear) {
            throw std::runtime_error("Spline cut contacts need additional junction resolution on face " +
                                     std::to_string(id) + " between cuts " +
                                     std::to_string(a.cut) + " and " + std::to_string(b.cut));
          }
        }
      }
    }
    if (!planar.cuts.empty()) {
      require(work.predicates > 0,"Spline junction work budget exhausted");
      planar.model = model;
      auto remaining = policy;
      remaining.max_pairs = std::max(size_t(1),policy.max_pairs-checked.size());
      remaining.max_events = std::max(size_t(1), policy.max_events - result.events.size());
      remaining.max_junction_visits = work.predicates;
      auto flat = has_conics ? discover_planar_mixed_cut_crossings(planar, remaining) :
                               discover_planar_cut_crossings(planar, remaining);
      require(flat.status == PlanarCutCrossings::Status::Resolved, flat.message.c_str());
      if (has_analytic_quadric) {
        // Mixed fits are certified between their existing graph endpoints.
        // Keep both analytic charts' proofs when no new junction is needed.
        remaining.max_pairs -= std::min(remaining.max_pairs - 1, flat.compared_pairs);
        remaining.max_junction_visits -= flat.junction_visits;
        const auto curved = discover_quadric_cut_crossings(planar, remaining);
        require(curved.status == QuadricCutCrossings::Status::Resolved, curved.message.c_str());
        require(flat.events.empty() && curved.events.empty(),
                "Analytic cuts alongside spline cuts need a shared junction proof");
        result.compared_pairs += curved.compared_pairs;
        result.junction_visits += curved.junction_visits;
      }
      require(flat.events.size() <= policy.max_events - result.events.size(),
              "Spline cut junction event budget exhausted");
      for (auto &event : flat.events) {
        event.id = Id(result.events.size() + 1);
        result.events.push_back(std::move(event));
      }
      result.junction_visits += flat.junction_visits;
      result.compared_pairs += flat.compared_pairs;
    }
    result.compared_pairs += checked.size();
    result.junction_visits += policy.max_junction_visits-work.predicates;
    require(result.compared_pairs <= policy.max_pairs,"Spline junction pair budget exhausted");
    result.status = PlanarCutCrossings::Status::Resolved;
  }
  catch (const std::exception &failure) {
    result.status = PlanarCutCrossings::Status::Unresolved;
    result.message = failure.what();
    result.events.clear();
  }
  return result;
}

namespace {
struct VerifiedSectionTrims {
  const std::vector<Crossing> *spline = nullptr;
  const std::vector<Crossing> *plane = nullptr;
  const std::set<Id> *coplanar_edges = nullptr;
  Id proved_native_rim = 0;
};

/** Only the identified finite edges can lie on this chart line. The rest of a
 * connected bounded trim must stay on one side, with any contact at one of
 * the identified edge's original vertices. */
bool trim_has_only_axis_borders(const FaceTrim &trim,
                                std::span<const TrimBorder *const> native,
                                int axis,
                                double value,
                                ClipWork &work,
                                bool allow_rounded_ends)
{
  if (native.empty()) {
    return false;
  }
  std::map<Id, Vec3> native_ends;
  std::set<Id> native_edges;
  for (const TrimBorder *border : native) {
    work.visit();
    native_edges.insert(border->edge.id);
    for (int end = 0; end < 2; ++end) {
      const double t = end_parameter(border->edge, end);
      const Vec3 uv = evaluate(border->map, t);
      const auto [at, added] = native_ends.emplace(border->edge.vertices[end], uv);
      if ((!added && at->second != uv) ||
          (!exact_point(border->map, t, uv, work) &&
           !(allow_rounded_ends &&
             curve_interval_near_vertex(border->map, t, t, uv, uv_tolerance, work))))
      {
        return false;
      }
    }
  }
  int side = 0;
  const auto same_side = [&](int sign) {
    if (!sign || (side && side != sign)) {
      return false;
    }
    side = sign;
    return true;
  };
  for (const TrimBorder &border : trim.borders) {
    if (native_edges.contains(border.edge.id)) {
      continue;
    }
    const Edge &edge = border.edge;
    const Curve &map = border.map;
    if (map.kind != CurveKind::Line) {
      const auto bounds = bound_trim_curve(map, edge.start, edge.end, work);
      const int strict = !bounds ? 0 : bounds->max[axis] < value ? -1 :
                                        bounds->min[axis] > value ? 1 : 0;
      if (strict) {
        if (!same_side(strict)) {
          return false;
        }
        continue;
      }
      if (map.kind != CurveKind::BSpline || !map.spline ||
          map.spline->degree > detail::max_exact_spline_degree)
      {
        return false;
      }
      const auto &spline = *map.spline;
      const auto [low, high] = std::minmax(edge.start, edge.end);
      const auto control_side = [&]() {
        const size_t count = spline.poles.size();
        const double start = spline.knots[spline.degree], end = spline.knots[count];
        if (spline.knots.front() != start || spline.knots.back() != end) {
          return 0;
        }
        // Clamped splines with positive weights can reach the isoline only
        // at a clamped endpoint if all interior controls are strictly sided.
        int hull_side = 0;
        for (size_t i = 0; i < count; ++i) {
          work.visit();
          const double coordinate = spline.poles[i][axis];
          const int sign = (coordinate > value) - (coordinate < value);
          if (!sign) {
            if (i != 0 && i + 1 != count) {
              return 0;
            }
          }
          else if (!hull_side || hull_side == sign) {
            hull_side = sign;
          }
          else {
            return 0;
          }
        }
        if (!hull_side) {
          return 0;
        }
        for (int i = 0; i < 2; ++i) {
          const double parameter = end_parameter(edge, i);
          const bool zero = (parameter == start && spline.poles.front()[axis] == value) ||
                            (parameter == end && spline.poles.back()[axis] == value);
          if (zero) {
            const auto anchor = native_ends.find(edge.vertices[i]);
            if (anchor == native_ends.end() ||
                !exact_point(map, parameter, anchor->second, work))
            {
              return 0;
            }
          }
        }
        return hull_side;
      }();
      if (control_side) {
        if (!same_side(control_side)) {
          return false;
        }
        continue;
      }
      std::vector<double> breaks{low};
      for (const double knot : spline.knots) {
        work.visit();
        if (low < knot && knot < high && knot > breaks.back()) {
          breaks.push_back(knot);
        }
      }
      breaks.push_back(high);
      // Positive Bernstein bases keep each open span strictly on the
      // material side unless the entire span lies on the isoline.
      for (size_t i = 1; i < breaks.size(); ++i) {
        const auto span = homogeneous_bernstein_span(spline, breaks[i - 1], breaks[i], work);
        bool leaves = false;
        for (int j = 0; j <= spline.degree; ++j) {
          work.visit();
          auto height = span[j][axis];
          if (!detail::exact::accumulate_scaled(height, span[j][3], -value)) {
            return false;
          }
          if (height.back()) {
            if (!same_side(height.back() > 0 ? 1 : -1)) {
              return false;
            }
            leaves = true;
            continue;
          }
          if (j != 0 && j != spline.degree) {
            continue;
          }
          const double t = j == 0 ? breaks[i - 1] : breaks[i];
          const Id end = t == edge.start ? edge.vertices[0] :
                         t == edge.end ? edge.vertices[1] : 0;
          const auto at = native_ends.find(end);
          if (!end || at == native_ends.end() || !exact_point(map, t, at->second, work)) {
            return false;
          }
        }
        if (!leaves) {
          return false;
        }
      }
      continue;
    }
    bool leaves_section = false;
    for (int end = 0; end < 2; ++end) {
      const double t = end_parameter(edge, end);
      work.visit();
      const auto sign = product_sum_sign({{map.origin[axis]}, {map.u[axis], t}, {-value}});
      if (!sign) {
        return false;
      }
      if (*sign) {
        if (!same_side(*sign)) {
          return false;
        }
        leaves_section = true;
        continue;
      }
      const auto native_end = native_ends.find(edge.vertices[end]);
      if (native_end == native_ends.end() || !exact_point(map, t, native_end->second, work)) {
        return false;
      }
    }
    if (!leaves_section) {
      return false;
    }
  }
  return side != 0;
}

bool trim_has_only_isoline_borders(const FaceTrim &trim,
                                   std::span<const TrimBorder *const> native,
                                   const SplinePlaneIsoline &isoline,
                                   ClipWork &work,
                                   bool allow_rounded_ends = false)
{
  return trim_has_only_axis_borders(
      trim, native, isoline.fixed_axis, isoline.root.parameter, work, allow_rounded_ends);
}

bool trim_has_only_isoline_border(const FaceTrim &trim,
                                  const TrimBorder &native,
                                  const SplinePlaneIsoline &isoline,
                                  ClipWork &work)
{
  const std::array border{&native};
  return trim_has_only_isoline_borders(trim, border, isoline, work);
}

/** A spline rim can extend beyond the shared edge if the finite plane's only
 * contact with its exact section line is already on the shared edges. */
bool planar_trim_has_only_shared_line(const FaceTrim &trim,
                                      std::span<const TrimBorder *const> common,
                                      const RationalBSplineCurve &section,
                                      ClipWork &work)
{
  if (common.empty() || std::ranges::any_of(trim.borders, [&](const TrimBorder &border) {
        work.visit();
        return border.rounded_plane_projection;
      }))
  {
    return false;
  }
  for (int axis = 0; axis < 2; ++axis) {
    const double value = section.poles.front()[axis];
    if (section.poles.back()[axis] != value) {
      continue;
    }
    std::vector<const TrimBorder *> on_line;
    for (const TrimBorder *border : common) {
      work.visit();
      const Curve &map = border->map;
      if ((map.kind == CurveKind::Line && map.origin[axis] == value && map.u[axis] == 0) ||
          (map.kind == CurveKind::BSpline && map.spline &&
           std::ranges::all_of(map.spline->poles, [&](Vec3 pole) {
             work.visit();
             return pole[axis] == value;
           })))
      {
        on_line.push_back(border);
      }
    }
    if (trim_has_only_axis_borders(trim, on_line, axis, value, work,
                                   /*allow_rounded_ends=*/true))
    {
      return true;
    }
  }
  return false;
}

/** A straight section can already be represented by several shared native
 * rim edges. Match both chart maps and the spatial carrier over each finite
 * edge before accepting a complete cover of the section. */
bool shared_rims_cover_section(const std::array<FaceTrim, 2> &trims,
                               const SplinePlaneSectionCurve &section,
                               const SplinePlaneIsoline &isoline,
                               const Surface &second_support,
                               ClipWork &work)
{
  const auto affine = [](const Curve &curve) {
    return curve.kind == CurveKind::Line || straight_spline(curve);
  };
  if (!straight_spline(section.spatial) || section.parameter_curves[0].kind != CurveKind::Line) {
    return false;
  }
  auto maps = section.parameter_curves;
  if (const auto &projection = trims[1].projection) {
    const detail::PlanarProjection axes{projection->axis(0), projection->axis(1)};
    size_t visits = 0;
    const bool exact = detail::project_planar_arc(
        section.spatial, second_support, axes, maps[1], visits, work.predicates);
    work.visit(visits);
    if (!exact) {
      return false;
    }
  }
  if (!affine(maps[1])) {
    return false;
  }
  const int along = 1 - isoline.fixed_axis;
  const Curve &reference = maps[0];
  if (reference.origin[along] != 0 || reference.u[along] != 1) {
    return false;
  }
  if (trims[1].projection && section.spline_uv_error == 0) {
    // The complete roof contact can already be a shared rim even when
    // its stored world endpoints use a different rounded parameter.
    std::vector<const TrimBorder *> common, planar_common;
    for (const TrimBorder &border : trims[0].borders) {
      work.visit();
      if (border.map.kind != CurveKind::Line ||
          border.map.origin[isoline.fixed_axis] != isoline.root.parameter ||
          border.map.u[isoline.fixed_axis] != 0)
      {
        continue;
      }
      const auto other = std::ranges::find_if(trims[1].borders, [&](const TrimBorder &candidate) {
        work.visit();
        return candidate.edge.id == border.edge.id;
      });
      if (other == trims[1].borders.end()) {
        continue;
      }
      const bool in_plane = border.spatial.kind == CurveKind::Line ?
                                detail::exact::line_plane_sign(
                                    second_support, border.spatial, border.edge.start) == 0 &&
                                    detail::exact::line_plane_sign(
                                        second_support, border.spatial, border.edge.end) == 0 :
                                border.spatial.spline &&
                                    spline_has_exact_plane_incidence(
                                        *border.spatial.spline, second_support, work);
      if (in_plane) {
        common.push_back(&border);
        planar_common.push_back(&*other);
      }
    }
    const size_t allowance = std::min(work.predicates, size_t(16384));
    ClipWork proof{0, 0, allowance};
    bool complete = false;
    try {
      complete = trim_has_only_isoline_borders(trims[0], common, isoline, proof,
                                               /*allow_rounded_ends=*/true) ||
                 planar_trim_has_only_shared_line(trims[1], planar_common, *maps[1].spline, proof);
    }
    catch (const std::runtime_error &) {
      // Keep the range proof below when this trim needs more work.
    }
    work.visit(allowance - proof.predicates);
    if (complete) {
      return true;
    }
  }

  // A support section can extend beyond a previously trimmed face. Bound
  // both outlines in the varying coordinate before looking for shared rims.
  // Use exact endpoint extrema for affine maps, so adjacent saved ranges
  // do not acquire an artificial overlap from rounded interval bounds.
  std::array<double, 2> required = section.interval;
  for (int side = 0; side < 2; ++side) {
    const Curve &map = maps[side];
    const auto &[start, end] = section.interval;
    const Vec3 a = evaluate(map, start), b = evaluate(map, end);
    const Vec3 direction = b - a;
    const int axis = std::abs(direction.x) >= std::abs(direction.y) ? 0 : 1;
    if (a[axis] == b[axis] || !exact_point(map, start, a, work) ||
        !exact_point(map, end, b, work))
    {
      continue;
    }
    std::array<double, 2> extent{INFINITY, -INFINITY};
    bool bounded = true;
    for (const TrimBorder &border : trims[side].borders) {
      work.visit();
      const auto [first, last] = std::minmax(border.edge.start, border.edge.end);
      const Vec3 p = evaluate(border.map, first), q = evaluate(border.map, last);
      if (affine(border.map) && exact_point(border.map, first, p, work) &&
          exact_point(border.map, last, q, work))
      {
        extent[0] = std::min({extent[0], p[axis], q[axis]});
        extent[1] = std::max({extent[1], p[axis], q[axis]});
        continue;
      }
      const auto bounds = bound_trim_curve(border.map, first, last, work);
      if (!bounds) {
        bounded = false;
        break;
      }
      extent[0] = std::min(extent[0], bounds->min[axis]);
      extent[1] = std::max(extent[1], bounds->max[axis]);
    }
    if (!bounded || !std::isfinite(extent[0]) || !std::isfinite(extent[1])) {
      continue;
    }
    const auto parameter_bound = [&](double uv, bool lower) -> std::optional<double> {
      work.visit(2);
      using namespace detail::exact;
      auto numerator = product_sum({{start, b[axis]}, {-end, a[axis]}, {uv, end}, {-uv, start}});
      const auto denominator = product_sum({{b[axis]}, {-a[axis]}});
      const auto t = numerator && denominator ? rounded_ratio(*numerator, *denominator) : std::nullopt;
      if (!t || !accumulate_scaled(*numerator, *denominator, -*t)) {
        return {};
      }
      if (numerator->back() == 0) {
        return t;
      }
      const bool root_above = (numerator->back() > 0) == (denominator->back() > 0);
      return lower == root_above ? *t : std::nextafter(*t, lower ? -INFINITY : INFINITY);
    };
    const bool increases = a[axis] < b[axis];
    const auto first = parameter_bound(extent[increases ? 0 : 1], true);
    const auto last = parameter_bound(extent[increases ? 1 : 0], false);
    if (first) {
      required[0] = std::max(required[0], *first);
    }
    if (last) {
      required[1] = std::min(required[1], *last);
    }
  }
  if (required[1] < required[0]) {
    return true;
  }
  const auto shared_point = [&](double t) {
    const Vec3 point = evaluate(section.spatial, t);
    if (!exact_point(section.spatial, t, point, work)) {
      return false;
    }
    std::set<Id> first_vertices;
    for (int side = 0; side < 2; ++side) {
      const Curve &map = maps[side];
      const Vec3 uv = evaluate(map, t);
      if (!exact_point(map, t, uv, work)) {
        return false;
      }
      for (const TrimBorder &border : trims[side].borders) {
        work.visit();
        for (int end = 0; end < 2; ++end) {
          const Id vertex = border.edge.vertices[end];
          const double s = end_parameter(border.edge, end);
          if (!vertex || !exact_point(border.map, s, uv, work) ||
              !exact_point(border.spatial, s, point, work))
          {
            continue;
          }
          if (side == 0) {
            first_vertices.insert(vertex);
          }
          else if (first_vertices.contains(vertex)) {
            // Both trimmed faces already use the same native point.
            return true;
          }
        }
      }
    }
    return false;
  };
  if (required[0] == required[1]) {
    return shared_point(required[0]);
  }
  std::map<Id, const TrimBorder *> right;
  for (const TrimBorder &border : trims[1].borders) {
    work.visit();
    if (affine(border.map)) {
      right.emplace(border.edge.id, &border);
    }
  }
  std::vector<std::array<double, 2>> covered;
  for (const TrimBorder &border : trims[0].borders) {
    work.visit();
    const auto match = right.find(border.edge.id);
    if (match == right.end() || !affine(border.map) || !affine(border.spatial)) {
      continue;
    }
    std::array<double, 2> span;
    bool verified = true;
    for (int end = 0; end < 2; ++end) {
      const double t = end_parameter(border.edge, end);
      const Vec3 uv = evaluate(border.map, t);
      const double s = uv[along];
      const Vec3 point = evaluate(border.spatial, t);
      const Vec3 other_uv = evaluate(maps[1], s);
      if (!exact_point(border.map, t, uv, work) || !exact_point(reference, s, uv, work) ||
          !exact_point(border.spatial, t, point, work) ||
          !exact_point(section.spatial, s, point, work) ||
          !exact_point(maps[1], s, other_uv, work) ||
          !exact_point(match->second->map, t, other_uv, work))
      {
        verified = false;
        break;
      }
      span[end] = s;
    }
    if (verified) {
      if (span[1] < span[0]) {
        std::swap(span[0], span[1]);
      }
      covered.push_back(span);
    }
  }
  std::ranges::sort(covered);
  const auto covers = [&](double first, double last) {
    if (first == last) {
      return shared_point(first);
    }
    double tip = first;
    for (const auto &[start, end] : covered) {
      work.visit();
      if (start > tip) {
        return false;
      }
      tip = std::max(tip, end);
      if (tip >= last) {
        return true;
      }
    }
    return false;
  };
  if (covers(required[0], required[1])) {
    return true;
  }

  // Earlier trims can leave gaps between the original edges on this isoline.
  // Account for every remaining edge range and verify that the rest of the
  // outline lies to one side before excluding the gaps.
  std::vector<const TrimBorder *> rims;
  const int fixed = isoline.fixed_axis;
  for (const TrimBorder &border : trims[0].borders) {
    work.visit();
    if (border.map.kind != CurveKind::Line || border.map.origin[fixed] != isoline.root.parameter ||
        border.map.u[fixed] != 0)
    {
      continue;
    }
    const double a = border.edge.start, b = border.edge.end;
    const Vec3 p = evaluate(border.map, a), q = evaluate(border.map, b);
    if (!exact_point(border.map, a, p, work) || !exact_point(border.map, b, q, work)) {
      return false;
    }
    const double first = std::max(required[0], std::min(p[along], q[along]));
    const double last = std::min(required[1], std::max(p[along], q[along]));
    if (first <= last && !covers(first, last)) {
      return false;
    }
    rims.push_back(&border);
  }
  return trim_has_only_isoline_borders(trims[0], rims, isoline, work);
}

/** The carrier of an isoline can overlap a border of the chart while the
 * finite, previously split portions lie entirely outside the planar face.
 * Check both the lifted UV interval and the stored spatial rim. A supporting
 * plane may touch a rim only at a common native vertex. */
bool split_isoline_rims_clear(const Model &source,
                              const std::array<FaceTrim, 2> &trims,
                              const Surface &support,
                              const SplinePlaneIsoline &isoline,
                              double tolerance,
                              ClipWork &work)
{
  const auto &s = *support.spline;
  if (s.u_degree != 1 || s.v_degree != 1 || s.u_count != 2 || s.v_count != 2) {
    return false;
  }
  const int fixed = isoline.fixed_axis;
  std::vector<const TrimBorder *> rims;
  for (const TrimBorder &rim : trims[0].borders) {
    work.visit();
    if (!straight_spline(rim.map) || !straight_spline(rim.spatial) ||
        rim.map.spline->poles[0][fixed] != isoline.root.parameter ||
        rim.map.spline->poles[1][fixed] != isoline.root.parameter)
    {
      continue;
    }
    rims.push_back(&rim);
  }
  if (!trim_has_only_isoline_borders(trims[0], rims, isoline, work)) {
    return false;
  }
  for (const TrimBorder *rim : rims) {
    const Edge &edge = rim->edge;
    const auto &p = rim->spatial.spline->poles;
    const auto &uv = rim->map.spline->poles;
    const auto visit = [&]() { work.visit(); };
    const auto a = detail::exact_spline_chart_point(s, uv[0], visit);
    const auto b = detail::exact_spline_chart_point(s, uv[1], visit);
    if (!a || !b || edge.start != rim->map.spline->knots[1] ||
        edge.end != rim->map.spline->knots[2] ||
        edge.start != rim->spatial.spline->knots[1] ||
        edge.end != rim->spatial.spline->knots[2])
    {
      return false;
    }
    const auto separates = [&](int axis) {
      using namespace detail::exact;
      if (p[0][axis] == p[1][axis]) {
        return false;
      }
      const int dir = p[1][axis] > p[0][axis] ? 1 : -1;
      for (const int end : {0, 1}) {
        const int side = end ? dir : -dir;
        double limit = p[end][axis];
        // Bound the exact bilinear lift independently of the stored
        // reparameterization. Positive weights keep it between its endpoints.
        for (const auto *point : {&*a, &*b}) {
          work.visit();
          if ((*point)[3].back() <= 0) {
            return false;
          }
          const auto value = rounded_ratio((*point)[axis], (*point)[3]);
          if (!value || !std::isfinite(*value)) {
            return false;
          }
          const double bound = std::nextafter(*value, side > 0 ? INFINITY : -INFINITY);
          limit = side > 0 ? std::max(limit, bound) : std::min(limit, bound);
        }
        const Id id = edge.vertices[end];
        const auto clear = [&](const TrimBorder &opposite) {
          const Curve &curve = opposite.spatial;
          const Edge &trim = opposite.edge;
          const auto endpoint = [&](int i) {
            return limit == p[end][axis] && trim.vertices[i] == id &&
                   curve_interval_near_vertex(curve, end_parameter(trim, i), end_parameter(trim, i),
                                              vertex(source, id)->position, tolerance / 16, work) &&
                   curve_interval_near_vertex(rim->spatial, end_parameter(edge, end),
                                              end_parameter(edge, end), vertex(source, id)->position,
                                              tolerance / 16, work);
          };
          work.visit();
          bool strict = false;
          if (curve.kind == CurveKind::Line) {
            for (int i : {0, 1}) {
              const auto sign = product_sum_sign({{curve.origin[axis]},
                                                  {curve.u[axis], end_parameter(trim, i)},
                                                  {-limit}});
              if (!sign || (*sign != side && (*sign || !endpoint(i)))) {
                return false;
              }
              strict |= *sign != 0;
            }
            return strict;
          }
          if (!curve.spline) {
            return false;
          }
          const auto &data = *curve.spline;
          for (size_t i = 0; i < data.poles.size(); ++i) {
            work.visit();
            if (!(data.weights[i] > 0)) {
              return false;
            }
            const double v = data.poles[i][axis];
            if ((v - limit) * side > 0) {
              strict = true;
              continue;
            }
            if (v != limit || (i != 0 && i + 1 != data.poles.size()) ||
                data.knots.front() != trim.start || data.knots.back() != trim.end ||
                !endpoint(i ? 1 : 0))
            {
              return false;
            }
          }
          return strict;
        };
        if (std::ranges::all_of(trims[1].borders, clear)) {
          return true;
        }
      }
      return false;
    };
    if (!separates(trims[1].projection->axis(0)) && !separates(trims[1].projection->axis(1))) {
      return false;
    }
  }
  return true;
}

/** A ray from the finite spline rim can leave the planar face without crossing
 * its outline. Equality on the ray's start is allowed only at an existing
 * shared endpoint. Native endpoint positions can represent rounded parameters. */
bool finite_isoline_rims_clear_planar_trim(const Model &source,
                                          const std::array<FaceTrim, 2> &trims,
                                          const Surface &spline,
                                          const SplinePlaneIsoline &isoline,
                                          double tolerance,
                                          ClipWork &work)
{
  const auto &projection = *trims[1].projection;
  const int fixed = isoline.fixed_axis;
  std::vector<const TrimBorder *> rims;
  for (const TrimBorder &rim : trims[0].borders) {
    work.visit();
    if (rim.map.kind == CurveKind::Line && rim.map.origin[fixed] == isoline.root.parameter &&
        rim.map.u[fixed] == 0)
    {
      rims.push_back(&rim);
    }
  }
  if (rims.empty()) {
    return false;
  }

  const auto coordinate = [](const Curve &line, double t, int axis) {
    return detail::exact::product_sum({{line.origin[axis]}, {line.u[axis], t}});
  };
  const auto compare = [&](Expansion a, const Expansion &b) -> std::optional<int> {
    work.visit();
    if (!detail::exact::accumulate_scaled(a, b, -1)) {
      return {};
    }
    return (a.back() > 0) - (a.back() < 0);
  };
  for (const TrimBorder *rim : rims) {
    work.visit();
    const auto lifted = detail::exact_affine_spline_rim_lift(spline, rim->map);
    if (!lifted || rim->spatial.kind != CurveKind::Line) {
      return false;
    }
    const int x = projection.axis(0), y = projection.axis(1);
    const Edge &edge = rim->edge;
    for (int end = 0; end < 2; ++end) {
      const double t = end_parameter(edge, end);
      const Vec3 stored = vertex(source, edge.vertices[end])->position;
      for (const Curve *carrier : {&*lifted, &rim->spatial}) {
        for (int axis = 0; axis < 3; ++axis) {
          work.visit();
          const auto value = coordinate(*carrier, t, axis);
          if (!value || detail::exact::rounded_ratio(*value, {1}) != stored[axis]) {
            return false;
          }
        }
        if (!curve_interval_near_vertex(*carrier, t, t, stored, tolerance, work)) {
          return false;
        }
      }
    }
    Surface fence{0, SurfaceKind::Plane, lifted->origin, lifted->u};
    fence.v[projection.omitted] = 1;
    const auto clears_along = [&](int along) {
      if (lifted->u[along] == 0 || rim->spatial.origin[along] != lifted->origin[along] ||
          rim->spatial.u[along] != lifted->u[along])
      {
        return false;
      }
      auto low = coordinate(*lifted, edge.start, along);
      auto high = coordinate(*lifted, edge.end, along);
      if (!low || !high) {
        return false;
      }
      auto ends = edge.vertices;
      if ((edge.start < edge.end) != (lifted->u[along] > 0)) {
        std::swap(low, high);
        std::swap(ends[0], ends[1]);
      }
      bool clear_negative = true, clear_positive = true;
      for (const TrimBorder &opposite : trims[1].borders) {
        work.visit();
        const Curve &curve = opposite.spatial;
        const Edge &trim = opposite.edge;
        if (curve.kind == CurveKind::Line) {
          const auto a = coordinate(curve, trim.start, along);
          const auto b = coordinate(curve, trim.end, along);
          if (!a || !b) {
            return false;
          }
          const auto clears = [&](std::optional<int> first,
                                  std::optional<int> last,
                                  int direction,
                                  Id corner) {
            if (!first || !last || *first * direction < 0 || *last * direction < 0 ||
                (!*first && !*last))
            {
              return false;
            }
            return (*first && *last) ||
                   (corner && trim.vertices[*first ? 1 : 0] == corner);
          };
          if (clears(compare(*a, *low), compare(*b, *low), -1, ends[0]) ||
              clears(compare(*a, *high), compare(*b, *high), 1, ends[1]))
          {
            continue;
          }
          const auto first = detail::exact::line_plane_sign(fence, curve, trim.start);
          const auto last = detail::exact::line_plane_sign(fence, curve, trim.end);
          const Id corner = first && *first ? trim.vertices[1] : trim.vertices[0];
          const Id shared = (corner == ends[0] || corner == ends[1]) ? corner : 0;
          clear_negative &= clears(first, last, -1, shared);
          clear_positive &= clears(first, last, 1, shared);
        }
        else {
          const auto box = bound_trim_curve(curve, trim.start, trim.end, work);
          if (!box) {
            return false;
          }
          const auto before = compare({box->max[along]}, *low);
          const auto after = compare({box->min[along]}, *high);
          if ((before && *before < 0) || (after && *after > 0)) {
            continue;
          }
          for (double a : {box->min[x], box->max[x]}) {
            for (double b : {box->min[y], box->max[y]}) {
              work.visit();
              Curve corner;
              corner.origin[x] = a;
              corner.origin[y] = b;
              const auto side = detail::exact::line_plane_sign(fence, corner, 0);
              clear_negative &= side && *side < 0;
              clear_positive &= side && *side > 0;
            }
          }
        }
        if (!clear_negative && !clear_positive) {
          return false;
        }
      }
      return true;
    };
    // Either projected axis can define the finite strip. Prefer the one with
    // the larger variation, then try the other if its original map also agrees.
    const bool prefer_x = std::abs(lifted->u[x]) >= std::abs(lifted->u[y]);
    if (!clears_along(prefer_x ? x : y) && !clears_along(prefer_x ? y : x)) {
      return false;
    }
  }
  return trim_has_only_isoline_borders(trims[0], rims, isoline, work, true);
}

std::optional<Curve> refit_planar_section_span(const Curve &section,
                                               const Edge &trim,
                                               const Surface &plane,
                                               Vec3 first,
                                               Vec3 last,
                                               double tolerance,
                                               ClipWork &work,
                                               bool allow_rounded_controls = false);

/** A planar cap can retain the exact section as part of its original rim.
 * Reuse that edge when the cap is bounded by the section's full carrier and
 * the spline face uses exactly the same finite interval at the cut station. */
std::optional<detail::SplinePlaneFaceCuts> collect_spline_cap_rim(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<FaceTrim, 2> &trims,
    const SplinePlaneSectionCurves &sections,
    const BoundaryPlaneOptions &options,
    size_t max_cuts,
    ClipWork &work)
{
  if (!max_cuts || options.max_events < 2 || !trims[1].projection ||
      sections.discovery.state != SplinePlaneSectionState::Isolines ||
      sections.curves.size() != 1 || sections.discovery.isolines.size() != 1 ||
      !faces[1]->holes.empty() || trims[1].borders.size() < 2 ||
      trims[1].borders.front().spatial.kind != CurveKind::BSpline ||
      trims[0].borders.size() != 4)
  {
    return {};
  }
  const auto &isoline = sections.discovery.isolines.front();
  const auto &section = sections.curves.front();
  const auto &map = section.parameter_curves[0];
  const int fixed = isoline.fixed_axis, varying = 1 - fixed;
  const double station = isoline.root.parameter;
  if (isoline.root.tangent || isoline.root.lower != isoline.root.upper ||
      section.spline_uv_error != 0 || map.kind != CurveKind::Line ||
      map.origin[fixed] != station || map.u[fixed] != 0 ||
      map.origin[varying] != 0 || map.u[varying] != 1)
  {
    return {};
  }
  const auto rectangle = detail::affine_trim_rectangle(source, *faces[0], work.predicates);
  if (!rectangle) {
    return {};
  }
  const std::array profile{rectangle->domain.min[varying], rectangle->domain.max[varying]};
  const std::array sweep{rectangle->domain.min[fixed], rectangle->domain.max[fixed]};
  if (profile[0] < section.interval[0] || profile[1] > section.interval[1] ||
      station < sweep[0] || station > sweep[1])
  {
    return {};
  }
  const TrimBorder *rim = nullptr;
  std::vector<std::array<double, 2>> cap_intervals;
  for (const TrimBorder &border : trims[1].borders) {
    work.visit();
    if (border.rounded_plane_projection ||
        !detail::same_curve_coefficients(section.spatial, border.spatial, work.predicates))
    {
      return {};
    }
    const auto [lo, hi] = std::minmax(border.edge.start, border.edge.end);
    cap_intervals.push_back({lo, hi});
    if (lo == profile[0] && hi == profile[1] && !rim) {
      rim = &border;
    }
    else if (lo < profile[1] && profile[0] < hi) {
      return {};
    }
  }
  if (!rim) {
    return {};
  }
  const auto &carrier = *rim->spatial.spline;
  std::sort(cap_intervals.begin(), cap_intervals.end());
  double covered = carrier.knots[carrier.degree];
  for (const auto &[low, high] : cap_intervals) {
    work.visit();
    if (low != covered || !(low < high)) {
      return {};
    }
    covered = high;
  }
  if (covered != carrier.knots[carrier.poles.size()]) {
    return {};
  }
  detail::SplinePlaneFaceCuts result;
  if (station == sweep[0] || station == sweep[1]) {
    return trims[0].borders[rectangle->sides[fixed][station == sweep[1]].front()].edge.id == rim->edge.id ?
               std::optional(std::move(result)) : std::nullopt;
  }
  const double tolerance = options.tolerance.distance;
  const Edge &edge = rim->edge;
  for (int end = 0; end < 2; ++end) {
    const double t = end_parameter(edge, end);
    const auto &rail = trims[0].borders[rectangle->sides[varying][t == profile[1]].front()];
    const Vec3 position = vertex(source, edge.vertices[end])->position;
    if (rail.spatial.kind != CurveKind::Line) {
      return {};
    }
    const auto split = detail::exact_line_point_parameter(rail.spatial, rail.edge, position, tolerance);
    if (!split || !exact_point(rim->spatial, t, position, work) ||
        !exact_point(rail.map, split->parameter, evaluate(map, t), work))
    {
      return {};
    }
    result.events.push_back({Id(end + 1), position,
                             {{edge.id, t}, {rail.edge.id, split->parameter, split->rounded}},
                             edge.vertices[end]});
  }
  auto plane_map = rim->original->parameter_curve;
  if (!plane_map) {
    const auto projected = planar_parameter_curve(rim->spatial, edge, *supports[1], tolerance);
    if (!projected) {
      return {};
    }
    plane_map = std::make_shared<const Curve>(*projected);
  }
  const double plane_tolerance = rim->original->parameter_curve ?
                                     rim->original->parameter_tolerance : tolerance;
  result.cuts.push_back({1, rim->spatial, edge.start, edge.end, 1, 2,
                         {{faces[0]->id, false, std::make_shared<const Curve>(map), tolerance},
                          {faces[1]->id, rim->original->reversed, std::move(plane_map),
                           plane_tolerance, true}},
                         edge.id});
  return result;
}

detail::SplinePlaneFaceCuts clip_spline_sections(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<const SurfaceDomain *, 2> &charts,
    const SplinePlaneSectionCurves &sections,
    BoundaryPlaneOptions options,
    size_t max_cuts,
    bool spline_trim_inside_plane = false,
    VerifiedSectionTrims verified = {},
    size_t join_verification_visits = 0,
    bool allow_rounded_plane_projection = false);

SurfaceDomain spline_root_strip(const SplinePlaneIsoline &isoline, const SurfaceDomain &chart)
{
  SurfaceDomain strip = chart;
  const int fixed = isoline.fixed_axis;
  // Surface bounds require a nonempty box even for an exact root.
  strip.min[fixed] = std::max(chart.min[fixed], std::nextafter(isoline.root.lower, -INFINITY));
  strip.max[fixed] = std::min(chart.max[fixed], std::nextafter(isoline.root.upper, INFINITY));
  return strip;
}

std::optional<int> chart_coordinate_side(const Curve &map,
                                         double t,
                                         int axis,
                                         double coordinate,
                                         ClipWork &work);

bool stable_spline_strip_borders(const FaceTrim &trim,
                                const SplinePlaneIsoline &isoline,
                                ClipWork &work,
                                const auto &prove_crossing,
                                const std::function<bool(const TrimBorder &)> &prove_independent = {})
{
  const int fixed = isoline.fixed_axis;
  for (const TrimBorder &border : trim.borders) {
    const bool independent = border.map.kind == CurveKind::BSpline && !straight_spline(border.map);
    if (independent) {
      if (!prove_independent || border.map.spline->degree > detail::max_exact_spline_degree) {
        return false;
      }
      const auto affine = affine_spline_axis(
          *border.map.spline, uniform_weights(*border.map.spline), fixed, work);
      if (!affine || !identity_spline_parameter_map(*affine, work)) return false;
    }
    std::array<std::array<int, 2>, 2> signs;
    for (int axis_side = 0; axis_side < 2; ++axis_side) {
      const double t = axis_side == 0 ? border.edge.start : border.edge.end;
      for (int strip_side = 0; strip_side < 2; ++strip_side) {
        const double bound = strip_side == 0 ? isoline.root.lower : isoline.root.upper;
        const auto sign = chart_coordinate_side(border.map, t, fixed, bound, work);
        if (!sign || *sign == 0) return false;
        signs[axis_side][strip_side] = *sign;
      }
      if (signs[axis_side][0] != signs[axis_side][1]) return false;
    }
    if (signs[0][0] == signs[1][0]) continue;
    if (independent) {
      if (!prove_independent(border)) return false;
      continue;
    }
    const int along = 1 - fixed;
    if (border.map.kind != CurveKind::Line || border.map.u[along] != 0 ||
        border.map.origin[fixed] != 0 || border.map.u[fixed] != 1 ||
        !prove_crossing(border, border.map.origin[along]))
    {
      return false;
    }
  }
  return true;
}

bool has_affine_spline_trims(const FaceTrim &trim)
{
  return std::any_of(trim.borders.begin(), trim.borders.end(),
                     [](const TrimBorder &border) { return straight_spline(border.map); }) &&
         std::all_of(trim.borders.begin(), trim.borders.end(), [](const TrimBorder &border) {
           return border.map.kind == CurveKind::Line || straight_spline(border.map);
         });
}

std::optional<int> chart_coordinate_side(const Curve &map,
                                         double t,
                                         int axis,
                                         double coordinate,
                                         ClipWork &work)
{
  work.visit();
  if (map.kind == CurveKind::Line) {
    return product_sum_sign({{map.origin[axis]}, {map.u[axis], t}, {-coordinate}});
  }
  auto point = exact_spline_position(*map.spline, t, work);
  if (!detail::exact::accumulate_scaled(point[axis], point[3], -coordinate)) return {};
  return point[axis].back() > 0 ? 1 : point[axis].back() < 0 ? -1 : 0;
}

/** Follow a saved affine trim using its native parameter. The spatial
 * edge must isolate its own plane crossing inside the surface root cell. */
bool cut_saved_rounded_isoline_border(const TrimBorder &border,
                                       const SplinePlaneIsoline &isoline,
                                       const SplinePlaneSectionCurve &section,
                                       const Surface &plane,
                                       double tolerance,
                                       ClipWork &work,
                                       std::vector<Crossing> &hits)
{
  const int fixed = isoline.fixed_axis, along = 1 - fixed;
  const auto &root = isoline.root;
  std::array<int, 2> signs;
  for (int i = 0; i < 2; ++i) {
    const double t = end_parameter(border.edge, i);
    const auto low = chart_coordinate_side(border.map, t, fixed, root.lower, work);
    const auto high = chart_coordinate_side(border.map, t, fixed, root.upper, work);
    if (!low || !high || !*low || *low != *high) return false;
    signs[i] = *low;
  }
  if (border.spatial.kind != CurveKind::BSpline || !work.visits || !work.coefficients)
    return false;
  const auto crossings = detail::intersect_spline_plane_with_work(
      border.spatial, border.edge, plane, {tolerance, work.visits, work.coefficients, true},
      &work.predicates);
  work.visits -= crossings.visited;
  work.coefficients -= crossings.coefficient_updates;
  if (crossings.status != SplinePlaneStatus::Complete ||
      crossings.intersection.state == EdgePlaneState::Coincident)
    return false;
  if (signs[0] == signs[1]) return crossings.roots.empty();
  for (const double t : {border.edge.start, border.edge.end}) {
    if (chart_coordinate_side(border.map, t, fixed, t, work) != 0) return false;
  }
  if (crossings.roots.size() != 1) return false;
  const auto &native = crossings.roots.front();
  if (native.tangent || native.parameter != root.parameter ||
      native.lower < root.lower || native.upper > root.upper ||
      !(std::min(border.edge.start, border.edge.end) < native.lower &&
        native.upper < std::max(border.edge.start, border.edge.end)))
    return false;
  std::optional<Vec3> point;
  EdgeIntersectionParameter attachment{border.edge.id, native.parameter};
  if (native.lower == native.upper) {
    const Vec3 p = evaluate(border.spatial, native.parameter);
    if (exact_point(border.spatial, native.parameter, p, work)) point = p;
  }
  else {
    point = detail::represented_spline_plane_root(border.spatial, plane, native, tolerance);
    attachment.rounded_spline_root = RoundedSplinePlaneRoot{plane.id, native.lower, native.upper};
  }
  if (!point) return false;
  const Vec3 uv = evaluate(border.map, native.parameter);
  const double cut_t = uv[along];
  const auto [start, end] = section.interval;
  if (uv[fixed] != root.parameter || !(start <= cut_t && cut_t <= end)) return false;
  const Edge interval{0, 0, {}, start, end};
  const auto spatial_t = detail::exact_straight_edge_parameter(
      section.spatial, interval, *point, [&]() { work.visit(); });
  // The saved trim and the isoline have the same certified rounded root.
  // Evaluating the affine section at this chart parameter can give the exact
  // stored junction even when its unrounded line has no exact inverse there.
  const bool shared_parameter = spatial_t ?
      std::abs((long double)*spatial_t - cut_t) <= uv_tolerance / 16 :
      native.lower != native.upper && straight_spline(section.spatial) &&
          evaluate(section.spatial, cut_t) == *point;
  if (!shared_parameter ||
      !curve_interval_near_vertex(section.spatial, cut_t, cut_t, *point, tolerance, work))
    return false;
  hits.push_back({cut_t, attachment, false, SectionJoin{*point, std::nullopt}});
  return true;
}

bool matches_clamped_spline_border(const TrimBorder &border,
                                  double offset,
                                  const RationalBSplineSurface &spline,
                                  const SurfaceDomain &chart,
                                  int fixed,
                                  ClipWork &work)
{
  const int along = 1 - fixed;
  if ((offset != chart.min[along] && offset != chart.max[along]) ||
      border.spatial.kind != CurveKind::BSpline)
  {
    return false;
  }
  // The adjacent face searches the same original edge. Identical controls
  // ensure both discoveries isolate the same root.
  const auto &c = *border.spatial.spline;
  const bool upper = offset == chart.max[along];
  const size_t count = fixed == 0 ? spline.u_count : spline.v_count;
  if (c.degree != (fixed == 0 ? spline.u_degree : spline.v_degree) ||
      c.knots != (fixed == 0 ? spline.u_knots : spline.v_knots) || c.poles.size() != count)
  {
    return false;
  }
  work.visit(count);
  for (size_t i = 0; i < count; ++i) {
    const size_t index = fixed == 0 ? (upper ? spline.v_count - 1 : 0) * count + i :
                                     i * spline.u_count + (upper ? spline.u_count - 1 : 0);
    if (c.poles[i] != spline.poles[index] || c.weights[i] != c.weights.front()) return false;
  }
  return true;
}

bool projected_trim_contains_bounds(const FaceTrim &trim,
                                    const SurfaceBounds &bounds,
                                    PlaneProjection projection,
                                    double tolerance,
                                    ClipWork &work)
{
  if (!work.predicates) return false;
  SurfaceUV low, high;
  for (int axis = 0; axis < 2; ++axis) {
    const int coordinate = projection.axis(axis);
    low[axis] = std::nextafter(bounds.min[coordinate] - tolerance, -INFINITY);
    high[axis] = std::nextafter(bounds.max[coordinate] + tolerance, INFINITY);
  }
  const auto inside = trim.classifier.classify_rectangle(
      low, high, std::max(uv_tolerance, tolerance), work.predicates);
  work.predicates -= inside.visited;
  return inside.status == UVArrangementStatus::Success && inside.inside;
}

bool planar_trim_contains_bounds(const FaceTrim &trim,
                                 const SurfaceBounds &bounds,
                                 double tolerance,
                                 ClipWork &work)
{
  return projected_trim_contains_bounds(trim, bounds, *trim.projection, tolerance, work);
}

struct RuledPlaneSection {
  std::optional<SplinePlaneIsoline> isoline;
  double strip_radius = 0;
  SplinePlaneSectionCurve fitted;
  /** The exact projected intersection, independent of the position along each ruling. */
  Curve projected;
};

bool finish_ruled_section(RuledPlaneSection &section,
                          RationalBSplineCurve fitted,
                          RationalBSplineCurve projected,
                          const Surface &support,
                          const Surface &plane,
                          double tolerance,
                          size_t &verification_left)
{
  const auto spatial = bspline_curve(std::move(fitted));
  const auto exact_projection = bspline_curve(std::move(projected));
  if (!spatial || !exact_projection || !verification_left) return false;
  const auto [start, end] = section.fitted.interval;
  const Edge interval{0, 0, {}, start, end};
  const auto verified = check_parameter_curve(*spatial, section.fitted.parameter_curves[0],
                                               support, interval, tolerance / 4, nullptr,
                                               nullptr, verification_left);
  verification_left -= verified.visited;
  if (verified.status != ParameterCurveStatus::Verified) return false;
  const auto plane_map = planar_parameter_curve(*spatial, interval, plane, tolerance / 4);
  if (!plane_map) return false;
  section.fitted.spatial = *spatial;
  section.fitted.parameter_curves[1] = *plane_map;
  section.projected = *exact_projection;
  return true;
}

/** A plane crosses each ruling once in a narrow common strip. If the
 * projection drops the ruling direction, the true projected curve has the
 * original control coordinates. This supplies an independent trim witness
 * for a nearby, exactly plane-incident spatial representation. */
std::optional<RuledPlaneSection> ruled_plane_section(const RationalBSplineSurface &s,
                                                     const Surface &support,
                                                     const SurfaceDomain &chart,
                                                     const Surface &plane,
                                                     PlaneProjection projection,
                                                     int fixed,
                                                     double tolerance,
                                                     size_t &verification_left,
                                                     ClipWork &work)
{
  using namespace detail::exact;
  const int along = 1 - fixed;
  const std::array degrees{s.u_degree, s.v_degree};
  const std::array counts{s.u_count, s.v_count};
  const std::array knots{&s.u_knots, &s.v_knots};
  if (degrees[fixed] != 1 || counts[fixed] != 2) return {};
  for (int axis = 0; axis < 2; ++axis) {
    const auto &knot = *knots[axis];
    if (chart.min[axis] != knot.front() || chart.max[axis] != knot.back() ||
        knot[degrees[axis]] != knot.front() || knot[counts[axis]] != knot.back())
      return {};
  }
  const double low = chart.min[fixed], high = chart.max[fixed];
  const auto width = product_sum({{high}, {-low}});
  if (!width) return {};
  work.visit(s.poles.size());
  const auto pole_index = [&](size_t i, bool upper) {
    return fixed == 0 ? i * s.u_count + size_t(upper) : size_t(upper) * s.u_count + i;
  };
  const auto height = [&](Vec3 p) {
    work.visit();
    Curve point;
    point.origin = p;
    return line_plane_value(plane, point, 0);
  };
  const auto first = height(s.poles[pole_index(0, false)]);
  const auto last = height(s.poles[pole_index(0, true)]);
  Expansion numerator, denominator;
  if (!first || !last || !accumulate_scaled(numerator, *last, low) ||
      !accumulate_scaled(numerator, *first, -high) ||
      !accumulate_scaled(denominator, *last, 1) || !accumulate_scaled(denominator, *first, -1))
    return {};
  const auto fixed_parameter = rounded_ratio(numerator, denominator);
  if (!fixed_parameter) return {};
  const double rounded = *fixed_parameter;
  const double lower = std::nextafter(rounded, -INFINITY), upper = std::nextafter(rounded, INFINITY);
  if (!(low < lower && upper < high)) return {};
  const int lower_sign = first->back() < 0 ? -1 : 1;
  const auto inside_strip = [&](const Expansion &a, const Expansion &b, double t, int sign) {
    work.visit();
    Expansion value;
    return accumulate_scaled(value, a, high) && accumulate_scaled(value, a, -t) &&
           accumulate_scaled(value, b, t) && accumulate_scaled(value, b, -low) &&
           (sign < 0 ? value.back() < 0 : value.back() > 0);
  };
  const long double fraction_width = ((long double)upper - lower) / ((long double)high - low);
  RationalBSplineCurve fitted, projected;
  fitted.degree = projected.degree = degrees[along];
  fitted.knots = projected.knots = *knots[along];
  for (size_t i = 0; i < counts[along]; ++i) {
    const size_t ia = pole_index(i, false), ib = pole_index(i, true);
    const Vec3 a = s.poles[ia], b = s.poles[ib];
    if (s.weights[ia] != s.weights[ib] || projection.project(a) != projection.project(b))
      return {};
    const auto ha = height(a), hb = height(b);
    if (!ha || !hb || !inside_strip(*ha, *hb, lower, lower_sign) ||
        !inside_strip(*ha, *hb, upper, -lower_sign) ||
        2 * fraction_width * std::abs((long double)b[projection.omitted] - a[projection.omitted]) >
            (long double)tolerance / 16)
      return {};
    // Errors in the proposed control cannot enter the proof of the root strip.
    const int axis = projection.omitted;
    const auto sum = product_sum({{high, a[axis]}, {-rounded, a[axis]},
                                  {rounded, b[axis]}, {-low, b[axis]}});
    const auto value = sum ? rounded_ratio(*sum, *width) : std::nullopt;
    if (!value) return {};
    Vec3 point = a;
    point[axis] = *value;
    const auto on_plane = detail::exact_plane_point(
        point, plane, tolerance / 16, [&]() { work.visit(); });
    if (!on_plane) return {};
    fitted.poles.push_back(*on_plane);
    fitted.weights.push_back(s.weights[ia]);
    projected.poles.push_back(projection.project(a));
    projected.weights.push_back(s.weights[ia]);
  }
  RuledPlaneSection result;
  result.fitted.interval = {chart.min[along], chart.max[along]};
  result.isoline = SplinePlaneIsoline{fixed, {rounded, lower, upper}, result.fitted.interval};
  Curve &map = result.fitted.parameter_curves[0];
  map.origin[fixed] = rounded;
  map.u[along] = 1;
  if (!finish_ruled_section(result, std::move(fitted), std::move(projected), support, plane,
                            tolerance, verification_left))
    return {};
  return result;
}

/** Certify a narrow band around a diagonal in a polynomial ruled surface.
 * With several linear spans, prove monotonicity across the original rows
 * and bound their height difference from interpolation of the outer rows.
 * Opposite strict signs after that allowance enclose the unique crossing. */
std::optional<RuledPlaneSection> ruled_diagonal_plane_section(
    const RationalBSplineSurface &s,
    const Surface &support,
    const SurfaceDomain &chart,
    const Surface &plane,
    PlaneProjection projection,
    int fixed,
    double tolerance,
    size_t &verification_left,
    ClipWork &work)
{
  using namespace detail::exact;
  const int along = 1 - fixed;
  const std::array degrees{s.u_degree, s.v_degree};
  const std::array counts{s.u_count, s.v_count};
  const std::array knots{&s.u_knots, &s.v_knots};
  const int degree = degrees[along];
  if (degrees[fixed] != 1 || degree > detail::max_exact_spline_degree) return {};
  for (int axis = 0; axis < 2; ++axis) {
    if ((axis == along && counts[axis] != size_t(degrees[axis] + 1)) ||
        (*knots[axis])[degrees[axis]] != chart.min[axis] ||
        (*knots[axis])[counts[axis]] != chart.max[axis] ||
        knots[axis]->front() != chart.min[axis] || knots[axis]->back() != chart.max[axis])
      return {};
  }
  const double low = chart.min[fixed], high = chart.max[fixed];
  const auto width = product_sum({{high}, {-low}});
  if (!width) return {};
  const auto row_index = [&](size_t along_index, size_t fixed_index) {
    return fixed == 0 ? along_index * s.u_count + fixed_index :
                        fixed_index * s.u_count + along_index;
  };
  const auto height = [&](Vec3 point) {
    work.visit();
    Curve c;
    c.origin = point;
    return line_plane_value(plane, c, 0);
  };
  const size_t spans = counts[fixed] - 1;
  const auto &transverse_knots = *knots[fixed];
  for (size_t row = 1; row <= spans; ++row) {
    work.visit();
    if (!(transverse_knots[row] < transverse_knots[row + 1])) return {};
  }

  struct Ruling {
    Vec3 first, last;
    Expansion low_height, high_height;
    double parameter;
  };
  std::vector<Ruling> rulings;
  rulings.reserve(counts[along]);
  long double max_height_delta = 0;
  int monotone_sign = 0;
  for (size_t i = 0; i < counts[along]; ++i) {
    work.visit();
    const size_t a = row_index(i, 0), b = row_index(i, spans);
    const Vec3 first = s.poles[a], last = s.poles[b];
    if (s.weights[a] != s.weights.front() || s.weights[b] != s.weights.front() ||
        projection.project(first) != projection.project(last))
      return {};
    const auto ha = height(first), hb = height(last);
    Expansion numerator, denominator;
    if (!ha || !hb || !accumulate_scaled(numerator, *hb, low) ||
        !accumulate_scaled(numerator, *ha, -high) ||
        !accumulate_scaled(denominator, *hb, 1) || !accumulate_scaled(denominator, *ha, -1))
      return {};
    const auto t = rounded_ratio(numerator, denominator);
    if (!t) return {};
    if (spans > 1) {
      const int direction = denominator.back() > 0 ? 1 : -1;
      if (monotone_sign && direction != monotone_sign) return {};
      monotone_sign = direction;
      auto previous = *ha;
      for (size_t row = 1; row <= spans; ++row) {
        const size_t index = row_index(i, row);
        const Vec3 point = s.poles[index];
        if (s.weights[index] != s.weights.front() ||
            projection.project(point) != projection.project(first))
          return {};
        const auto current = row == spans ? hb : height(point);
        if (!current) return {};
        auto step = *current;
        if (!accumulate_scaled(step, previous, -1) || !(direction * step.back() > 0))
          return {};
        previous = *current;
        if (row == spans) continue;
        const double knot = transverse_knots[row + 1];
        Expansion delta;
        if (!accumulate_scaled(delta, *current, high) ||
            !accumulate_scaled(delta, *current, -low) ||
            !accumulate_scaled(delta, *ha, -high) ||
            !accumulate_scaled(delta, *ha, knot) ||
            !accumulate_scaled(delta, *hb, -knot) ||
            !accumulate_scaled(delta, *hb, low))
          return {};
        // Bound the width-scaled difference in both directions. Positive
        // spline basis functions extend the maximum to the entire chart.
        long double bound = 0;
        for (long double component : delta) {
          if (component) bound = std::nextafter(bound + std::abs(component), INFINITY);
        }
        max_height_delta = std::max(max_height_delta, bound);
      }
    }
    rulings.push_back({first, last, *ha, *hb, *t});
  }
  const double start = rulings.front().parameter, end = rulings.back().parameter;
  if (start == end) return {};
  const double u0 = chart.min[along], u1 = chart.max[along];
  const auto rise = product_sum({{end}, {-start}}), run = product_sum({{u1}, {-u0}});
  const auto slope = rise && run ? rounded_ratio(*rise, *run) : std::nullopt;
  if (!slope) return {};
  const double intercept = std::fma(-*slope, u0, start);
  if (product_sum_sign({{intercept}, {*slope, u0}, {-start}}) != 0 ||
      product_sum_sign({{intercept}, {*slope, u1}, {-end}}) != 0)
    return {};

  const double magnitude = std::max(std::abs(start), std::abs(end));
  // The product of a degree-d Bernstein polynomial and an affine
  // function has d+2 controls. Clear their common positive divisor.
  const int low_sign = rulings.front().low_height.back() < 0 ? -1 : 1;
  if (monotone_sign && monotone_sign != -low_sign) return {};
  const auto opposite_strict_sides = [&](double radius) {
    for (const int side : {-1, 1}) {
      const int sign = -side * low_sign;
      const auto add_height = [&](Expansion &value, int i, double t, int factor) {
        work.visit();
        const auto &r = rulings[i];
        Expansion height;
        return accumulate_scaled(height, r.low_height, high) &&
               accumulate_scaled(height, r.low_height, -t) &&
               accumulate_scaled(height, r.low_height, -side * radius) &&
               accumulate_scaled(height, r.high_height, t) &&
               accumulate_scaled(height, r.high_height, side * radius) &&
               accumulate_scaled(height, r.high_height, -low) &&
               accumulate_scaled(value, height, factor);
      };
      for (int k = 0; k <= degree + 1; ++k) {
        Expansion value;
        if ((k <= degree && !add_height(value, k, start, degree + 1 - k)) ||
            (k > 0 && !add_height(value, k - 1, end, k)) ||
            (max_height_delta &&
             !accumulate_scaled(value, {max_height_delta}, -sign * (degree + 1))) ||
            !(value.back() * sign > 0))
          return false;
      }
    }
    return true;
  };
  double radius = 2 * (std::nextafter(magnitude, INFINITY) - magnitude);
  for (;; radius *= 2) {
    if (!(radius > 0 && radius < uv_tolerance) ||
        product_sum_sign({{std::min(start, end)}, {-radius}, {-low}}) != 1 ||
        product_sum_sign({{high}, {-std::max(start, end)}, {-radius}}) != 1)
      return {};
    if (opposite_strict_sides(radius)) break;
    if (spans == 1) return {};
  }
  RationalBSplineCurve fitted, projected;
  fitted.degree = projected.degree = degree;
  fitted.knots = projected.knots = *knots[along];
  const int coordinate = projection.omitted;
  for (const Ruling &r : rulings) {
    work.visit();
    const long double length = std::abs((long double)r.last[coordinate] - r.first[coordinate]);
    if (2 * radius * length / ((long double)high - low) > (long double)tolerance / 16)
      return {};
    const auto value = product_sum({{high, r.first[coordinate]},
                                    {-r.parameter, r.first[coordinate]},
                                    {r.parameter, r.last[coordinate]}, {-low, r.last[coordinate]}});
    const auto position = value ? rounded_ratio(*value, *width) : std::nullopt;
    if (!position) return {};
    Vec3 p = r.first;
    p[coordinate] = *position;
    const auto on_plane = detail::exact_plane_point(
        p, plane, tolerance / 16, [&]() { work.visit(); });
    if (!on_plane) return {};
    fitted.poles.push_back(*on_plane);
    fitted.weights.push_back(1);
    projected.poles.push_back(projection.project(r.first));
    projected.weights.push_back(1);
  }
  RuledPlaneSection result;
  result.strip_radius = radius;
  result.fitted.interval = {u0, u1};
  Curve &map = result.fitted.parameter_curves[0];
  map.origin[fixed] = intercept;
  map.u[fixed] = *slope;
  map.u[along] = 1;
  if (!finish_ruled_section(result, std::move(fitted), std::move(projected), support, plane,
                            tolerance, verification_left))
    return {};
  return result;
}

/** Certify the crossings of a straight section whose true endpoints are
 * enclosed by boxes. Strict signs exclude intersections at trim corners.
 * Disjoint parameter brackets preserve the order and bound the displacement
 * of the clipped endpoints within the verified section tolerance. */
bool rounded_isoline_clip_stable(const SplinePlaneSectionCurve &section,
                                 const FaceTrim &trim,
                                 const std::array<SurfaceBounds, 2> &tips,
                                 double tolerance,
                                 ClipWork &work)
{
  std::array<Vec3, 2> endpoints;
  std::array<std::array<Vec3, 4>, 2> corners;
  for (int i = 0; i < 2; ++i) {
    const double t = section.interval[i];
    const Vec3 point = evaluate(section.spatial, t);
    if (!exact_point(section.spatial, t, point, work)) return false;
    endpoints[i] = trim.projection->project(point);
    const Vec3 low = trim.projection->project(tips[i].min);
    const Vec3 high = trim.projection->project(tips[i].max);
    for (int j = 0; j < 4; ++j) {
      corners[i][j] = {(j & 1) ? std::max(high.x, endpoints[i].x) : std::min(low.x, endpoints[i].x),
                       (j & 2) ? std::max(high.y, endpoints[i].y) : std::min(low.y, endpoints[i].y),
                       0};
    }
  }
  const Curve chord{0, CurveKind::Line, endpoints[0], endpoints[1] - endpoints[0]};
  if (!exact_point(chord, 1, endpoints[1], work)) return false;
  const Vec3 delta = evaluate(section.spatial, section.interval[1]) -
                     evaluate(section.spatial, section.interval[0]);
  // Twice the sum of component magnitudes also covers the subtraction rounding.
  const long double extent = 2 * (std::abs((long double)delta.x) + std::abs((long double)delta.y) +
                                 std::abs((long double)delta.z));
  if (!(extent > 0) || !std::isfinite(extent)) return false;
  const double radius = std::min(.25L, (long double)tolerance / (32 * extent));
  const auto visit = [&]() { work.visit(); };
  const auto uniform_sign = [&](const auto &at) {
    int sign = 0;
    for (Vec3 a : corners[0]) {
      for (Vec3 b : corners[1]) {
        work.visit();
        const auto value = at(a, b);
        if (!value || !*value || (sign && *value != sign)) return 0;
        sign = *value;
      }
    }
    return sign;
  };

  std::vector<std::pair<double, double>> crossings;
  for (const TrimBorder &border : trim.borders) {
    work.visit();
    const Curve &line = border.map;
    if (line.kind != CurveKind::Line) return false;
    const Surface fence = uv_line_plane(line);
    const auto cut_side = [&](double t) {
      return uniform_sign([&](Vec3 a, Vec3 b) {
        // Orient the affine combination (1-t)*a + t*b against the trim line.
        return product_sum_sign({{line.u.x, a.y}, {-line.u.x, line.origin.y},
                                 {-line.u.x, t, a.y}, {line.u.x, t, b.y},
                                 {-line.u.y, a.x}, {line.u.y, line.origin.x},
                                 {line.u.y, t, a.x}, {-line.u.y, t, b.x}});
      });
    };
    const int start = cut_side(0), end = cut_side(1);
    if (!start || !end) return false;
    if (start == end) continue;

    const auto trim_side = [&](double t) {
      const Vec3 point = evaluate(line, t);
      if (!exact_point(line, t, point, work)) return 0;
      return uniform_sign([&](Vec3 a, Vec3 b) {
        return product_sum_sign({{b.x, point.y}, {-a.x, point.y}, {-b.x, a.y},
                                 {-b.y, point.x}, {a.y, point.x}, {b.y, a.x}});
      });
    };
    const int first = trim_side(border.edge.start), last = trim_side(border.edge.end);
    if (!first || !last) return false;
    if (first == last) continue;

    // The representative crosses the same finite edge as every possible
    // straight section in the two boxes. Prove a small common parameter bracket.
    const auto hit = detail::isolate_line_plane_root(fence, chord, visit);
    if (!hit) return false;
    const double low = hit->lower - radius, high = hit->upper + radius;
    if (!(0 < low && low < hit->lower && hit->upper < high && high < 1) ||
        ((long double)high - low) * extent > (long double)tolerance / 8 ||
        cut_side(low) != start || cut_side(high) != end)
    {
      return false;
    }
    crossings.emplace_back(low, high);
  }
  std::sort(crossings.begin(), crossings.end());
  for (size_t i = 1; i < crossings.size(); ++i) {
    if (!(crossings[i - 1].second < crossings[i].first)) return false;
  }
  return true;
}

/** Rows with identical positive weights have a common denominator. When
 * the rows are affine in the same native parameter, every intermediate
 * isocurve is affine as well, including the root inside the strip. */
bool affine_rounded_isoline_family(const RationalBSplineSurface &spline,
                                   int fixed,
                                   const SurfaceDomain &chart,
                                   ClipWork &work)
{
  const auto &knots = fixed == 0 ? spline.u_knots : spline.v_knots;
  const int degree = fixed == 0 ? spline.u_degree : spline.v_degree;
  const size_t count = fixed == 0 ? spline.u_count : spline.v_count;
  if (degree != 1 || count != 2 || knots[1] != knots.front() || knots[2] != knots.back() ||
      chart.min[fixed] != knots.front() || chart.max[fixed] != knots.back())
  {
    return false;
  }
  work.visit(spline.poles.size());
  const auto lower = spline_isocurve(spline, fixed, knots.front());
  const auto upper = spline_isocurve(spline, fixed, knots.back());
  if (!lower || !upper || lower->weights != upper->weights ||
      lower->degree > detail::max_exact_spline_degree)
  {
    return false;
  }
  for (const auto *row : {&*lower, &*upper}) {
    const bool uniform = uniform_weights(*row);
    for (int axis = 0; axis < 3; ++axis) {
      work.visit(row->poles.size());
      const bool constant = std::all_of(row->poles.begin(), row->poles.end(),
                                       [&](Vec3 point) {
        return point[axis] == row->poles.front()[axis];
      });
      if (!constant && !affine_spline_axis(*row, uniform, axis, work)) {
        return false;
      }
    }
  }
  return true;
}

/** Enclose the analytic and represented endpoints at the same chart
 * parameters. Affine interpolation then bounds the entire section. */
std::optional<std::array<SurfaceBounds, 2>> rounded_isoline_end_bounds(
    const RationalBSplineSurface &spline,
    const SplinePlaneIsoline &isoline,
    const SplinePlaneSectionCurve &section,
    const SurfaceDomain &chart,
    double tolerance,
    ClipWork &work)
{
  const int along = 1 - isoline.fixed_axis;
  const auto strip = spline_root_strip(isoline, chart);
  std::array<SurfaceBounds, 2> tips;
  for (int end = 0; end < 2; ++end) {
    SurfaceDomain tip = strip;
    const double parameter = section.interval[end];
    tip.min[along] = end == 0 ? parameter : std::nextafter(parameter, -INFINITY);
    tip.max[along] = end == 0 ? std::nextafter(parameter, INFINITY) : parameter;
    work.visit(spline.poles.size());
    const auto box = bound_surface(spline, tip);
    if (!box) {
      return {};
    }
    tips[end] = *box;
    const Vec3 point = evaluate(section.spatial, parameter);
    for (int axis = 0; axis < 3; ++axis) {
      const double error = std::max(point[axis] - box->min[axis], box->max[axis] - point[axis]);
      if (!(std::nextafter(error, INFINITY) <= tolerance / 16)) {
        return {};
      }
    }
  }
  return tips;
}

bool certify_rounded_planar_isoline(const Model &source,
                                     const Surface &support,
                                     const SplinePlaneIsoline &isoline,
                                     const SplinePlaneSectionCurve &section,
                                     const SurfaceDomain &chart,
                                     const FaceTrim &spline_trim,
                                     const FaceTrim &plane_trim,
                                     const Surface &plane,
                                     double tolerance,
                                     ClipWork &work)
{
  const auto &spline = *support.spline;
  const int along = 1 - isoline.fixed_axis;
  const auto &knots = along == 0 ? spline.u_knots : spline.v_knots;
  const int degree = along == 0 ? spline.u_degree : spline.v_degree;
  const size_t count = along == 0 ? spline.u_count : spline.v_count;
  work.visit(spline.poles.size());
  const auto prove_crossing = [&](const TrimBorder &border, double offset) {
    if (matches_clamped_spline_border(border, offset, spline, chart, isoline.fixed_axis, work))
      return true;
    if (border.spatial.kind != CurveKind::BSpline) return false;
    // A cut from a previous Boolean can bound the chart in its interior.
    // Check the original stored edge has the same isolated plane crossing.
    const auto hits = detail::intersect_spline_plane_with_work(
        border.spatial, border.edge, plane, {tolerance, 65536, 4194304, true},
        &work.predicates);
    if (hits.status != SplinePlaneStatus::Complete) return false;
    const auto &root = isoline.root;
    const auto same = std::find_if(hits.roots.begin(), hits.roots.end(), [&](const auto &hit) {
      return !hit.tangent && hit.parameter == root.parameter && hit.lower == root.lower &&
             hit.upper == root.upper;
    });
    const Vec3 point = evaluate(section.spatial, offset);
    return same != hits.roots.end() &&
           detail::represented_spline_plane_root(border.spatial, plane, root, tolerance) == point &&
           exact_point(section.spatial, offset, point, work);
  };
  // Matching weights on each pair of ruling poles make every contracted
  // transverse section affine, even if the weights vary along the other axis.
  bool linear_along = degree == 1 && count == 2;
  if (linear_along) {
    const size_t n = along == 0 ? spline.v_count : spline.u_count;
    for (size_t i = 0; i < n; ++i) {
      work.visit();
      const size_t a = along == 0 ? i * spline.u_count : i;
      const size_t b = along == 0 ? a + 1 : a + spline.u_count;
      linear_along &= spline.weights[a] == spline.weights[b];
    }
  }
  const auto prove_independent = [&](const TrimBorder &border) {
    const Edge interval{0, 0, {}, section.interval[0], section.interval[1]};
    std::vector<Crossing> hits;
    return cut_saved_translated_border(source, support, plane, border, section, interval,
                                       &isoline, tolerance, work, hits) &&
           hits.size() == 1 && hits.front().saved_section_root.has_value();
  };
  if (knots.front() != chart.min[along] || knots.back() != chart.max[along] ||
      (!linear_along && !affine_rounded_isoline_family(spline, isoline.fixed_axis, chart, work)) ||
      (!has_affine_spline_trims(spline_trim) &&
       !stable_spline_strip_borders(spline_trim, isoline, work, prove_crossing, prove_independent)))
  {
    return false;
  }
  const SurfaceDomain strip = spline_root_strip(isoline, chart);
  work.visit(spline.poles.size());
  const auto whole = bound_surface(spline, strip);
  if (!whole) return false;

  const auto tips = rounded_isoline_end_bounds(spline, isoline, section, chart, tolerance, work);
  return tips && (planar_trim_contains_bounds(plane_trim, *whole, tolerance, work) ||
                  rounded_isoline_clip_stable(section, plane_trim, *tips, tolerance, work));
}

/** Proportional plane heights on every spline pole prove that both planes
 * intersect the support in the same set. The positive weights cancel from
 * the coefficient comparisons. */
bool same_spline_plane_section(const RationalBSplineSurface &spline,
                               const Surface &first,
                               const Surface &second,
                               ClipWork &work)
{
  const auto visit = [&]() { work.visit(); };
  const auto first_height = detail::exact_plane_height(first, visit);
  const auto second_height = detail::exact_plane_height(second, visit);
  Expansion first_scale, second_scale;
  for (const Vec3 pole : spline.poles) {
    const detail::ExactHomogeneousPoint control{{{pole.x}, {pole.y}, {pole.z}, {1}}};
    auto a = first_height(control);
    auto b = second_height(control);
    if ((a.back() == 0) != (b.back() == 0)) {
      return false;
    }
    if (a.back() == 0) {
      continue;
    }
    if (first_scale.empty()) {
      first_scale = std::move(a);
      second_scale = std::move(b);
      continue;
    }
    Expansion difference{0};
    accumulate_product(difference, first_scale, b, 1, work);
    accumulate_product(difference, second_scale, a, -1, work);
    if (difference.back() != 0) {
      return false;
    }
  }
  return !first_scale.empty();
}

/** Recover the native trim only from its two original coedges, an exact
 * section identity, and an enclosure of the analytic section's endpoints. */
bool certify_saved_spline_rim(const Model &source,
                              const Face &incident,
                              const Edge &edge,
                              const Curve &spatial,
                              const Surface &cutter,
                              const SplinePlaneIsoline *section,
                              double tolerance,
                              ClipWork &work)
{
  if (spatial.kind != CurveKind::BSpline || spatial.spline->degree != 1 ||
      spatial.spline->poles.size() != 2)
  {
    return false;
  }
  const Surface *plane = nullptr, *patch = nullptr;
  const Curve *plane_map = nullptr, *chart_map = nullptr;
  bool incident_found = false;
  size_t uses = 0;
  for (const Face &f : source.faces) {
    work.visit();
    const auto collect = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        work.visit();
        if (use.edge != edge.id) {
          continue;
        }
        ++uses;
        incident_found |= f.id == incident.id;
        const Surface &support = *surface(source, f.surface);
        if (support.kind == SurfaceKind::Plane) {
          plane = &support;
          plane_map = use.parameter_curve.get();
        }
        else if (support.kind == SurfaceKind::BSpline) {
          patch = &support;
          chart_map = use.parameter_curve.get();
        }
      }
    };
    collect(f.outer);
    for (const auto &hole : f.holes) {
      collect(hole);
    }
  }
  if (uses != 2 || !incident_found || !plane || !plane_map || !patch || !chart_map ||
      chart_map->kind != CurveKind::Line)
  {
    return false;
  }
  const int along = chart_map->u.x == 1 ? 0 : 1, fixed = 1 - along;
  if (chart_map->u[along] != 1 || chart_map->u[fixed] != 0 || chart_map->u.z != 0 ||
      chart_map->origin[along] != 0 || chart_map->origin.z != 0 ||
      !same_spline_plane_section(*patch->spline, *plane, cutter, work))
  {
    return false;
  }
  const auto domain = spline_domain(*patch->spline);
  if (!domain) {
    return false;
  }
  const SurfaceDomain chart{{(*domain)[0].min, (*domain)[1].min},
                            {(*domain)[0].max, (*domain)[1].max}};
  SplineSurfacePlaneSections original;
  if (!section) {
    if (!work.visits || !work.coefficients) {
      return false;
    }
    original = intersect_spline_surface_plane(
        *patch, chart, *plane, {tolerance, work.visits, work.coefficients, true});
    work.visits -= original.visited;
    work.coefficients -= original.coefficient_updates;
    if (original.status != SplinePlaneStatus::Complete ||
        original.state != SplinePlaneSectionState::Isolines || original.isolines.size() != 1)
    {
      return false;
    }
    section = &original.isolines.front();
  }
  // Equal weights across each pair of ruling poles make the transverse
  // curve affine in V, even when the profile in U is curved.
  const bool affine_ruling = fixed == 0 && straight_spline(spatial) &&
                             detail::axis_aligned_spline_ruling(*patch);
  if (section->fixed_axis != fixed || section->root.tangent ||
      std::nextafter(section->root.lower, INFINITY) != section->root.upper ||
      chart_map->origin[fixed] != section->root.parameter ||
      !detail::spline_trim_in_chart(*chart_map, edge, chart) ||
      (!affine_ruling && !affine_rounded_isoline_family(*patch->spline, fixed, chart, work)) ||
      !validate_planar_parameter_curve(spatial, *plane_map, *plane, edge, tolerance / 16))
  {
    return false;
  }
  const size_t limit = std::min(work.predicates, size_t(8192));
  if (!limit) {
    return false;
  }
  const auto map_proof = check_parameter_curve(
      spatial, *chart_map, *patch, edge, tolerance / 16, nullptr, nullptr, limit);
  work.visit(map_proof.visited);
  if (map_proof.status != ParameterCurveStatus::Verified) {
    return false;
  }
  // Affinity along the isoline bounds the whole edge by the endpoint errors.
  for (int end = 0; end < 2; ++end) {
    const double t = end_parameter(edge, end);
    const Vec3 point = vertex(source, edge.vertices[end])->position;
    if (!curve_interval_near_vertex(spatial, t, t, point, tolerance / 16, work)) {
      return false;
    }
    SurfaceDomain tip = spline_root_strip(*section, chart);
    tip.min[along] = std::max(chart.min[along], std::nextafter(t, -INFINITY));
    tip.max[along] = std::min(chart.max[along], std::nextafter(t, INFINITY));
    work.visit(patch->spline->poles.size());
    const auto bounds = bound_surface(*patch->spline, tip);
    if (!bounds) {
      return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
      const double error = std::max(point[axis] - bounds->min[axis],
                                    bounds->max[axis] - point[axis]);
      if (!(std::nextafter(error, INFINITY) <= tolerance / 16)) {
        return false;
      }
    }
  }
  return true;
}

bool reuse_saved_spline_isoline(const Model &source,
                               const Face &spline_face,
                               const FaceTrim &spline_trim,
                               const Face &plane_face,
                               const Surface &plane,
                               const FaceTrim &plane_trim,
                               const SplinePlaneIsoline &section,
                               double tolerance,
                               ClipWork &work,
                               detail::SplinePlaneFaceCuts &result)
{
  if (section.root.tangent || section.root.lower == section.root.upper) {
    return false;
  }
  const int fixed = section.fixed_axis;
  for (const TrimBorder &border : spline_trim.borders) {
    work.visit();
    const Edge &edge = border.edge;
    if (border.map.kind != CurveKind::Line || border.map.origin[fixed] != section.root.parameter ||
        border.map.u[fixed] != 0 || !trim_has_only_isoline_border(spline_trim, border, section, work) ||
        !certify_saved_spline_rim(source, spline_face, edge, border.spatial, plane, &section,
                                 tolerance, work))
    {
      continue;
    }
    const auto bounds = bound_trim_curve(border.spatial, edge.start, edge.end, work);
    const auto plane_map = planar_parameter_curve(border.spatial, edge, plane, tolerance / 16);
    if (!bounds || !plane_map || !planar_trim_contains_bounds(plane_trim, *bounds, tolerance, work)) {
      continue;
    }
    for (int end = 0; end < 2; ++end) {
      const Vertex &point = *vertex(source, edge.vertices[end]);
      result.events.push_back(
          {Id(end + 1), point.position, {{edge.id, end_parameter(edge, end)}}, point.id});
    }
    const Coedge &original = *border.original;
    result.cuts.push_back({1, border.spatial, edge.start, edge.end, 1, 2,
                           {{spline_face.id, original.reversed, original.parameter_curve,
                             original.parameter_tolerance, true},
                            {plane_face.id, false, std::make_shared<const Curve>(*plane_map),
                             tolerance}},
                           edge.id});
    return true;
  }
  return false;
}

/** Resolve a rounded section through saved transverse borders. Prove that
 * the original chart and saved edge meet the plane at the same point, then
 * use the saved edge's split key on both incident faces. */
std::optional<std::vector<Crossing>> rounded_isoline_border_crossings(
    const Surface &support,
    const Surface &plane,
    const PlaneProjection &projection,
    const SurfaceDomain &chart,
    const FaceTrim &spline_trim,
    const SplinePlaneIsoline &isoline,
    const SplinePlaneSectionCurve &section,
    double tolerance,
    ClipWork &work)
{
  const int fixed = isoline.fixed_axis, along = 1 - fixed;
  const auto &root = isoline.root;
  if (root.tangent || std::nextafter(root.lower, INFINITY) != root.upper) {
    return {};
  }
  const auto visit = [&]() { work.visit(); };
  std::vector<Crossing> hits;
  for (const TrimBorder &border : spline_trim.borders) {
    if (border.map.kind != CurveKind::Line) {
      return {};
    }
    const Edge &edge = border.edge;
    const auto side = [&](double t) -> std::optional<int> {
      const auto a = chart_coordinate_side(border.map, t, fixed, root.lower, work);
      const auto b = chart_coordinate_side(border.map, t, fixed, root.upper, work);
      return a == b && a && *a ? a : std::nullopt;
    };
    const auto start = side(edge.start), end = side(edge.end);
    if (!start || !end) {
      return {};
    }
    const bool separated = start == end;
    if (!separated && (border.map.u[along] != 0 || border.map.u[fixed] != 1 ||
                       border.map.origin[fixed] != 0))
    {
      return {};
    }
    if (separated && border.spatial.kind == CurveKind::Line) {
      work.visit(2);
      const auto a = detail::exact::line_plane_sign(plane, border.spatial, edge.start);
      const auto b = detail::exact::line_plane_sign(plane, border.spatial, edge.end);
      if (a != b || !a || !*a) {
        return {};
      }
      continue;
    }
    if (border.spatial.kind == CurveKind::Line) {
      const auto limits = std::minmax(edge.start, edge.end);
      const double offset = border.map.origin[along];
      if (offset < section.interval[0] || offset > section.interval[1] ||
          !(limits.first < root.lower && root.upper < limits.second))
      {
        return {};
      }
      // Certify that the native line and the chart side are the same
      // affine function of the original edge parameter. Equal positive
      // weights and two matching exact controls prove the entire interval.
      const auto original = detail::exact_isoline_span_controls(
          *support.spline, fixed, offset, chart.min[fixed], chart.max[fixed], visit);
      if (!original || original->size() != 2 ||
          coordinate_difference((*original)[0][3], {1}, (*original)[1][3], {1}, work).back() != 0)
      {
        return {};
      }
      for (int control = 0; control < 2; ++control) {
        const double parameter = control ? chart.max[fixed] : chart.min[fixed];
        for (int axis = 0; axis < 3; ++axis) {
          work.visit();
          const auto native = detail::exact::product_sum(
              {{border.spatial.origin[axis]}, {border.spatial.u[axis], parameter}});
          if (!native || coordinate_difference((*original)[control][axis], (*original)[control][3],
                                                *native, {1}, work).back() != 0)
          {
            return {};
          }
        }
      }
      const auto native = detail::isolate_line_plane_root(plane, border.spatial, visit);
      if (!native || native->lower != root.lower || native->upper != root.upper) {
        return {};
      }
      const auto represented = detail::represented_line_plane_crossing(
          border.spatial, edge, plane, root.parameter, tolerance);
      if (!represented || represented->first != root.parameter ||
          !curve_interval_near_vertex(section.spatial, offset, offset, represented->second,
                                      tolerance / 16, work))
      {
        return {};
      }
      Crossing crossing{offset, {edge.id, represented->first, true}};
      crossing.represented_point = represented->second;
      hits.push_back(std::move(crossing));
      continue;
    }
    if (border.spatial.kind != CurveKind::BSpline || !work.visits || !work.coefficients) {
      return {};
    }
    const auto roots = detail::intersect_spline_plane_with_work(
        border.spatial, edge, plane, {tolerance, work.visits, work.coefficients, true},
        &work.predicates);
    work.visits -= roots.visited;
    work.coefficients -= roots.coefficient_updates;
    if (roots.status != SplinePlaneStatus::Complete) {
      return {};
    }
    if (separated) {
      if (roots.intersection.state != EdgePlaneState::Separated) {
        return {};
      }
      continue;
    }
    if (border.spatial.spline->degree != 1 || border.spatial.spline->poles.size() != 2 ||
        roots.roots.size() != 1)
    {
      return {};
    }
    const auto &hit = roots.roots.front();
    if (hit.tangent || std::min(edge.start, edge.end) >= hit.lower ||
        hit.upper >= std::max(edge.start, edge.end))
    {
      return {};
    }
    const double offset = border.map.origin[along];
    const auto &spatial_spline = *border.spatial.spline;
    const auto domain = spline_domain(spatial_spline);
    if (!domain || offset < section.interval[0] || offset > section.interval[1]) {
      return {};
    }
    const auto original = detail::exact_isoline_span_controls(
        *support.spline, fixed, offset, chart.min[fixed], chart.max[fixed], visit);
    if (!original || original->size() != 2) {
      return {};
    }
    bool matching = hit.parameter == root.parameter && hit.lower == root.lower &&
                    hit.upper == root.upper &&
                    domain->min == chart.min[fixed] && domain->max == chart.max[fixed];
    if (matching) {
      const auto native = homogeneous_bernstein_span(spatial_spline, domain->min, domain->max, work);
      for (int i = 0; i < 2 && matching; ++i) {
        for (int axis = 0; axis < 4 && matching; ++axis) {
          matching = coordinate_difference((*original)[i][axis], (*original)[0][3],
                                           native[i][axis], native[0][3], work).back() == 0;
        }
      }
    }
    if (!matching) {
      // Shortening the border can change its parameterization. If both
      // carriers project to the same point, their plane crossings still
      // have exactly the same position because this projection is injective.
      for (const int axis : {projection.axis(0), projection.axis(1)}) {
        const double value = spatial_spline.poles.front()[axis];
        if (value != spatial_spline.poles.back()[axis]) {
          return {};
        }
        for (const auto &control : *original) {
          if (coordinate_difference(control[axis], control[3], {value}, {1}, work).back() != 0) {
            return {};
          }
        }
      }
    }
    EdgeIntersectionParameter attachment{edge.id, hit.parameter};
    std::optional<Vec3> point;
    if (hit.lower == hit.upper) {
      const Vec3 position = evaluate(border.spatial, hit.parameter);
      if (!exact_point(border.spatial, hit.parameter, position, work) ||
          detail::exact::line_plane_sign(plane, {0, CurveKind::Line, position}, 0) != 0)
      {
        return {};
      }
      point = position;
    }
    else {
      point = detail::represented_spline_plane_root(border.spatial, plane, hit, tolerance);
      const bool canonical_affine = !point;
      if (canonical_affine) {
        point = detail::canonical_affine_spline_plane_root(
            border.spatial, plane, hit, tolerance, work.predicates);
      }
      attachment.rounded_spline_root = {plane.id, hit.lower, hit.upper, canonical_affine};
    }
    if (!point ||
        !curve_interval_near_vertex(section.spatial, offset, offset, *point, tolerance / 16, work))
    {
      return {};
    }
    Crossing crossing{offset, std::move(attachment)};
    crossing.represented_point = *point;
    const Vec3 section_uv = evaluate(section.parameter_curves[0], offset);
    const Vec3 border_uv = evaluate(border.map, hit.parameter);
    if (section_uv != border_uv) {
      // The source face and its shortened native border can round the same
      // crossing differently. Use the saved trim's exact chart endpoint and
      // let the section's fitted map verify that join across the entire cut.
      const double rounding = 64 * std::numeric_limits<double>::epsilon() *
                              std::max({1., length(section_uv), length(border_uv)});
      if (length(section_uv - border_uv) > rounding ||
          !exact_point(border.map, hit.parameter, border_uv, work))
      {
        return {};
      }
      crossing.join = SectionJoin{*point, border_uv, edge.id};
    }
    hits.push_back(std::move(crossing));
  }
  if (hits.size() < 2 || hits.size() % 2 != 0) {
    return {};
  }
  std::sort(hits.begin(), hits.end(), [](const Crossing &a, const Crossing &b) {
    return a.parameter < b.parameter;
  });
  if (std::adjacent_find(hits.begin(), hits.end(), [](const Crossing &a, const Crossing &b) {
        return a.parameter == b.parameter;
      }) != hits.end())
  {
    return {};
  }
  return hits;
}

/** With the spline stops fixed, try to exclude all planar-border contacts
 * from the retained part of the section using the two enclosures. */
bool planar_trim_contains_rounded_isoline(const RationalBSplineSurface &spline,
                                          const FaceTrim &plane_trim,
                                          const SplinePlaneIsoline &isoline,
                                          const SplinePlaneSectionCurve &section,
                                          const SurfaceDomain &chart,
                                          std::span<const Crossing> spline_crossings,
                                          double tolerance,
                                          ClipWork &work)
{
  const int along = 1 - isoline.fixed_axis;
  auto strip = spline_root_strip(isoline, chart);
  strip.min[along] = spline_crossings.front().parameter;
  strip.max[along] = spline_crossings.back().parameter;
  work.visit(spline.poles.size());
  const auto analytic = bound_surface(spline, strip);
  const auto spatial = bound_trim_curve(section.spatial, strip.min[along], strip.max[along], work);
  return analytic && spatial && planar_trim_contains_bounds(plane_trim, *analytic, tolerance, work) &&
         planar_trim_contains_bounds(plane_trim, *spatial, tolerance, work);
}

struct AffineSectionCrossing {
  detail::ExactHomogeneousPoint point;
  detail::ExactAffineFraction fraction;
};

AffineSectionCrossing affine_section_crossing(
    const std::array<detail::ExactHomogeneousPoint, 2> &ends,
    const Expansion &first_height,
    const Expansion &last_height,
    ClipWork &work)
{
  const int sign = last_height.back() > 0 ? 1 : -1;
  AffineSectionCrossing result;
  for (int axis = 0; axis < 4; ++axis) {
    auto &coord = result.point[axis];
    coord = {0};
    accumulate_product(coord, ends[0][axis], last_height, sign, work);
    accumulate_product(coord, ends[1][axis], first_height, -sign, work);
  }
  result.fraction.lower_weight = {0};
  result.fraction.upper_weight = {0};
  accumulate_product(result.fraction.lower_weight, ends[0][3], last_height, sign, work);
  accumulate_product(result.fraction.upper_weight, ends[1][3], first_height, -sign, work);
  return result;
}

/** A rounded fixed chart coordinate can shift the stored curve's meeting
 * with a planar trim. Intersect the original affine section with the finite
 * rim to give both incident face pairs the same native line contact. */
std::optional<std::vector<Crossing>> rounded_isoline_planar_crossings(
    const Surface &support,
    const Surface &plane,
    const FaceTrim &trim,
    const SplinePlaneIsoline &isoline,
    const SplinePlaneSectionCurve &section,
    double tolerance,
    ClipWork &work)
{
  const auto visit = [&]() { work.visit(); };
  const int fixed = isoline.fixed_axis;
  const auto &root = isoline.root;
  const auto point_at = [&](double t) {
    return detail::exact_affine_isoline_point(
        *support.spline, t, fixed, root.lower, root.upper, root.parameter, plane, visit);
  };
  const auto first = point_at(section.interval[0]);
  const auto last = point_at(section.interval[1]);
  if (!first || !last) {
    return {};
  }
  const std::array ends{*first, *last};
  const PlaneProjection &projection = *trim.projection;
  const int x = projection.axis(0), y = projection.axis(1);
  std::vector<Crossing> hits;
  for (const TrimBorder &border : trim.borders) {
    if (border.spatial.kind != CurveKind::Line) {
      return {};
    }
    const Curve &line = border.spatial;
    Surface fence;
    fence.origin = line.origin;
    fence.u = line.u;
    fence.v[projection.omitted] = 1;
    const auto height = detail::exact_plane_height(fence, visit);
    const auto start = height(*first), end = height(*last);
    if (!start.back() || !end.back()) {
      return {};
    }
    if ((start.back() < 0) == (end.back() < 0)) {
      continue;
    }

    // Combining the two homogeneous endpoints eliminates the fence height
    // without first rounding the section parameter or the spatial point.
    const auto crossing = affine_section_crossing(ends, start, end, work);
    const auto &point = crossing.point;
    const auto contact = detail::interior_line_spline_contact(
        line, border.edge, point, tolerance, visit);
    if (!contact) {
      // Reject a contact at an original rim vertex, and discard intersections
      // of the infinite carrier only when strictly outside the finite trim.
      const int axis = std::abs(line.u[x]) >= std::abs(line.u[y]) ? x : y;
      const auto side = [&](double t) -> std::optional<int> {
        visit();
        auto offset = point[axis];
        Expansion slope{0};
        if (!detail::exact::accumulate_scaled(offset, point[3], -line.origin[axis]) ||
            !detail::exact::accumulate_scaled(slope, point[3], line.u[axis]) ||
            !detail::exact::accumulate_scaled(offset, slope, -t))
        {
          return {};
        }
        return offset.back() < 0 ? -1 : offset.back() > 0 ? 1 : 0;
      };
      const auto a = side(border.edge.start), b = side(border.edge.end);
      if (!a || !b || !*a || *a != *b) {
        return {};
      }
      continue;
    }

    visit();
    const auto parameter = detail::rounded_affine_parameter(
        crossing.fraction, section.interval[0], section.interval[1]);
    if (!parameter || !(section.interval[0] < parameter->lower &&
                        parameter->upper < section.interval[1]) ||
        !curve_interval_near_vertex(section.spatial, parameter->lower, parameter->upper,
                                    contact->position, tolerance / 16, work)) {
      return {};
    }
    const double t = parameter->parameter;
    const Vec3 uv = evaluate(section.parameter_curves[0], t);
    RoundedIsolineRoot witness{root.lower, root.upper, fixed, projection.omitted, plane.id};
    if (parameter->lower != parameter->upper) {
      witness.source = RoundedLineRootSource::AffineIsoline;
      const auto verified = detail::affine_isoline_line_contact(
          *support.spline, plane, witness, uv, line, border.edge, tolerance, work.predicates);
      if (!verified || !detail::same_line_spline_contact(*verified, *contact)) {
        return {};
      }
    }
    Crossing hit{t, {border.edge.id, contact->parameter, true}};
    hit.attachment.rounded_line_spline = RoundedLineSplinePoint{
        section.spatial.spline, t, support.id, uv, witness};
    hit.represented_point = contact->position;
    hits.push_back(std::move(hit));
  }
  return hits;
}

/** When paired ruling controls have identical projected coordinates and
 * weights, the entire 2D section is independent of the fixed parameter.
 * Check that the stored section has precisely that basis and projection. */
bool projected_isoline_is_fixed(const RationalBSplineSurface &surface,
                                const SplinePlaneSectionCurve &section,
                                int fixed,
                                PlaneProjection projection,
                                ClipWork &work)
{
  const int along = 1 - fixed;
  const std::array degrees{surface.u_degree, surface.v_degree};
  const std::array counts{surface.u_count, surface.v_count};
  const std::array knots{&surface.u_knots, &surface.v_knots};
  const auto &stored = *section.spatial.spline;
  if (degrees[fixed] != 1 || counts[fixed] != 2 ||
      (*knots[fixed])[1] != knots[fixed]->front() ||
      (*knots[fixed])[2] != knots[fixed]->back() ||
      stored.degree != degrees[along] || stored.knots != *knots[along] ||
      stored.poles.size() != counts[along])
  {
    return false;
  }
  for (size_t i = 0; i < counts[along]; ++i) {
    work.visit();
    const size_t a = fixed == 0 ? i * surface.u_count : i;
    const size_t b = fixed == 0 ? a + 1 : a + surface.u_count;
    const Vec3 point = projection.project(surface.poles[a]);
    if (projection.project(surface.poles[b]) != point ||
        projection.project(stored.poles[i]) != point ||
        surface.weights[a] != surface.weights[b] ||
        product_sum_sign({{stored.weights[i], surface.weights[0]},
                          {-stored.weights[0], surface.weights[a]}}) != 0)
    {
      return false;
    }
  }
  return true;
}

/** A rounded isoline can be fully accounted for by one already shared rim.
 * A degree-one varying coordinate makes the section straight. Its retained
 * intervals can only end on a trim, so bounds on the outlines cover them. */
bool shared_rounded_isoline_covers_trims(const Model &source,
                                         const Surface &support,
                                         const SurfaceDomain &chart,
                                         const Surface &plane,
                                         const FaceTrim &roof,
                                         const FaceTrim &flat,
                                         const SplinePlaneIsoline &root,
                                         double tolerance,
                                         ClipWork &work)
{
  const int fixed = root.fixed_axis, along = 1 - fixed;
  const auto &spline = *support.spline;
  if (root.root.tangent || (along == 0 ? spline.u_degree : spline.v_degree) != 1 ||
      (along == 0 ? spline.u_count : spline.v_count) != 2)
  {
    return false;
  }
  const auto border_within = [&](const TrimBorder &border, int axis, double limit, int side) {
    const Curve &curve = border.spatial;
    const Edge &edge = border.edge;
    work.visit();
    if (curve.kind == CurveKind::Line) {
      for (double t : {edge.start, edge.end}) {
        const auto sign = product_sum_sign({{curve.origin[axis]}, {curve.u[axis], t}, {-limit}});
        if (!sign || *sign * side < 0) {
          return false;
        }
      }
      return true;
    }
    if (curve.spline) {
      work.visit(curve.spline->poles.size());
      return std::ranges::all_of(curve.spline->poles, [&](Vec3 p) {
        return side > 0 ? p[axis] >= limit : p[axis] <= limit;
      });
    }
    const auto bounds = bound_trim_curve(curve, edge.start, edge.end, work);
    return bounds && (side > 0 ? bounds->min[axis] >= limit : bounds->max[axis] <= limit);
  };
  const auto within = [&](const FaceTrim &trim, Id shared, int axis, double limit, int side) {
    return std::ranges::all_of(trim.borders, [&](const TrimBorder &border) {
      // The two original rim vertices establish the extent of the shared edge.
      return border.edge.id == shared || border_within(border, axis, limit, side);
    });
  };
  for (const TrimBorder &rim : roof.borders) {
    work.visit();
    const Edge &edge = rim.edge;
    if (rim.map.kind != CurveKind::Line || rim.map.u[fixed] != 0 ||
        !(rim.spatial.kind == CurveKind::Line || straight_spline(rim.spatial)) ||
        std::ranges::none_of(flat.borders, [&](const TrimBorder &b) { return b.edge.id == edge.id; }))
    {
      continue;
    }
    const auto amount = std::abs(rim.map.origin[fixed] - root.root.parameter);
    if (amount > 256 * std::numeric_limits<double>::epsilon() *
                     std::max(1., std::abs(root.root.parameter)))
    {
      continue;
    }
    std::array<Vec3, 2> points;
    bool tips = true;
    for (int end = 0; end < 2; ++end) {
      const double t = end_parameter(edge, end);
      points[end] = vertex(source, edge.vertices[end])->position;
      const double margin = std::min(tolerance / 16,
                                     1024 * std::numeric_limits<double>::epsilon() *
                                         std::max(1., length(points[end])));
      if (detail::exact::line_plane_sign(plane, {0, CurveKind::Line, points[end]}, 0) != 0 ||
          !curve_interval_near_vertex(rim.spatial, t, t, points[end], margin, work))
      {
        tips = false;
        break;
      }
      const double s = evaluate(rim.map, t)[along];
      auto box = spline_root_strip(root, chart);
      box.min[along] = std::max(chart.min[along], std::nextafter(s, -INFINITY));
      box.max[along] = std::min(chart.max[along], std::nextafter(s, INFINITY));
      work.visit(spline.poles.size());
      const auto point = bound_surface(spline, box);
      tips &= point && bounds_near_vertex(*point, points[end], margin);
    }
    if (!tips) {
      continue;
    }
    const auto &projection = *flat.projection;
    for (int axis : {projection.axis(0), projection.axis(1)}) {
      const auto [lo, hi] = std::minmax(points[0][axis], points[1][axis]);
      if (hi - lo <= tolerance) {
        continue;
      }
      const bool start = within(roof, edge.id, axis, lo, 1) || within(flat, edge.id, axis, lo, 1);
      const bool end = within(roof, edge.id, axis, hi, -1) || within(flat, edge.id, axis, hi, -1);
      if (start && end) {
        return true;
      }
      const int transverse = axis == projection.axis(0) ? projection.axis(1) : projection.axis(0);
      if (points[0][transverse] != points[1][transverse]) {
        continue;
      }
      // A stepped planar outline can continue past the shared rim at another
      // transverse coordinate. Any axial ray confined to the complete root
      // strip stays outside the bounded face if no border can enter that ray.
      work.visit(spline.poles.size());
      const auto strip = bound_surface(spline, spline_root_strip(root, chart));
      if (!strip) {
        continue;
      }
      const double left = std::nextafter(strip->min[transverse] - tolerance, -INFINITY);
      const double right = std::nextafter(strip->max[transverse] + tolerance, INFINITY);
      // In the shared interval, the rim must be the only outline that can
      // meet the strip. An independent border could introduce a new contact.
      if (std::ranges::all_of(flat.borders, [&](const TrimBorder &border) {
            if (border.edge.id == edge.id) {
              return true;
            }
            const bool clear_start = border_within(border, axis, lo, -1) &&
                                     (start || border_within(border, axis, lo, 1));
            const bool clear_end = border_within(border, axis, hi, 1) &&
                                   (end || border_within(border, axis, hi, -1));
            return clear_start || clear_end || border_within(border, transverse, left, -1) ||
                   border_within(border, transverse, right, 1);
          }))
      {
        return true;
      }
    }
  }
  return false;
}

/** A saved axial rim can start on a planar cap and end on the spline chart
 * boundary. The complete root strip proves the distance to all other
 * planar borders. The two limiting faces then account for both ends. */
bool reuse_saved_ruling_at_planar_cap(const Model &source,
                                     const Face &spline_face,
                                     const Surface &support,
                                     const SurfaceDomain &chart,
                                     const FaceTrim &roof,
                                     const Face &plane_face,
                                     const Surface &plane,
                                     const FaceTrim &wall,
                                     const SplinePlaneIsoline &root,
                                     int axis,
                                     double tolerance,
                                     ClipWork &work,
                                     detail::SplinePlaneFaceCuts &result)
{
  if (root.fixed_axis != 0 || root.root.tangent ||
      std::nextafter(root.root.lower, INFINITY) != root.root.upper ||
      axis == wall.projection->omitted ||
      !std::ranges::all_of(wall.borders, [](const TrimBorder &border) {
        return border.spatial.kind == CurveKind::Line;
      }))
  {
    return false;
  }
  const auto &spline = *support.spline;
  const bool increasing = spline.poles.front()[axis] < spline.poles[spline.u_count][axis];
  const SurfaceDomain strip = spline_root_strip(root, chart);
  work.visit(spline.poles.size());
  const auto full = bound_surface(spline, strip);
  if (!full) {
    return false;
  }
  const double margin = tolerance / 16;
  for (const TrimBorder &rim : roof.borders) {
    work.visit();
    if (rim.map.kind != CurveKind::Line || rim.map.origin.x != root.root.parameter ||
        rim.map.u.x != 0 ||
        (rim.spatial.kind != CurveKind::Line && !straight_spline(rim.spatial)))
    {
      continue;
    }
    const Edge &edge = rim.edge;
    std::array<Vec3, 2> positions, uv;
    bool matches = edge.vertices[0] != edge.vertices[1];
    for (int end = 0; matches && end < 2; ++end) {
      const double t = end_parameter(edge, end);
      uv[end] = evaluate(rim.map, t);
      positions[end] = vertex(source, edge.vertices[end])->position;
      SurfaceDomain tip = strip;
      tip.min[1] = std::max(chart.min[1], std::nextafter(uv[end].y, -INFINITY));
      tip.max[1] = std::min(chart.max[1], std::nextafter(uv[end].y, INFINITY));
      work.visit(spline.poles.size());
      const auto bounds = bound_surface(spline, tip);
      matches = uv[end].x == root.root.parameter && bounds &&
                bounds_near_vertex(*bounds, positions[end], margin) &&
                curve_interval_near_vertex(rim.spatial, t, t, positions[end], margin, work) &&
                detail::exact::line_plane_sign(plane, {0, CurveKind::Line, positions[end]}, 0) == 0;
    }
    if (!matches || std::abs(positions[0][axis] - positions[1][axis]) <= tolerance) {
      continue;
    }
    auto retained = *full;
    const auto [low, high] = std::minmax(positions[0][axis], positions[1][axis]);
    retained.min[axis] = std::nextafter(low - margin, -INFINITY);
    retained.max[axis] = std::nextafter(high + margin, INFINITY);
    const auto covered = [&](int cap) {
      const int far = 1 - cap;
      const double limit = positions[cap][axis];
      const bool above = limit < positions[far][axis];
      if (uv[far].y != (above == increasing ? chart.max[1] : chart.min[1])) {
        return false;
      }
      bool anchored = false;
      for (const TrimBorder &border : wall.borders) {
        std::array<int, 2> signs;
        for (int end = 0; end < 2; ++end) {
          const auto sign = chart_coordinate_side(
              border.spatial, end_parameter(border.edge, end), axis, limit, work);
          if (!sign || (above ? *sign < 0 : *sign > 0)) {
            return false;
          }
          signs[end] = *sign;
        }
        if (signs[0] == 0 && signs[1] == 0) {
          anchored |= std::ranges::find(border.edge.vertices, edge.vertices[cap]) !=
                      border.edge.vertices.end();
          continue;
        }
        const auto bounds = bound_trim_curve(
            border.spatial, border.edge.start, border.edge.end, work);
        if (!bounds || !std::ranges::any_of(
                           std::array{wall.projection->axis(0), wall.projection->axis(1)},
                           [&](int coordinate) {
                             const double gap = std::max(bounds->min[coordinate],
                                                         retained.min[coordinate]) -
                                                std::min(bounds->max[coordinate],
                                                         retained.max[coordinate]);
                             return std::nextafter(gap, -INFINITY) > tolerance;
                           }))
        {
          return false;
        }
      }
      return anchored;
    };
    if (!covered(0) && !covered(1)) {
      continue;
    }
    const auto plane_map = planar_parameter_curve(rim.spatial, edge, plane, margin);
    if (!plane_map || !work.predicates) {
      continue;
    }
    const Vec3 midpoint = wall.projection->project(
        evaluate(rim.spatial, std::midpoint(edge.start, edge.end)));
    const auto location = wall.classifier.classify(
        {midpoint.x, midpoint.y}, tolerance, work.predicates);
    work.visit(location.visited);
    if (location.status != UVArrangementStatus::Success || !location.inside) {
      continue;
    }
    for (int end = 0; end < 2; ++end) {
      result.events.push_back({Id(end + 1), positions[end],
                               {{edge.id, end_parameter(edge, end)}}, edge.vertices[end]});
    }
    const auto &original = *rim.original;
    result.cuts.push_back({1, rim.spatial, edge.start, edge.end, 1, 2,
                           {{spline_face.id, original.reversed, original.parameter_curve,
                             original.parameter_tolerance, true},
                            {plane_face.id, false, std::make_shared<const Curve>(*plane_map),
                             tolerance}},
                           edge.id});
    return true;
  }
  return false;
}

bool reuse_adjacent_ruling_at_planar_cap(const Model &source,
                                         const Face &spline_face,
                                         const Surface &support,
                                         const SurfaceDomain &chart,
                                         const FaceTrim &roof,
                                         const Face &plane_face,
                                         const Surface &plane,
                                         const FaceTrim &wall,
                                         const SplinePlaneIsoline &root,
                                         int axis,
                                         double tolerance,
                                         ClipWork &work,
                                         detail::SplinePlaneFaceCuts &result);

bool axial_wall_border_within(const TrimBorder &border,
                              int axis,
                              double limit,
                              int side,
                              ClipWork &work);

/** A support crossing can be correctly isolated without an exactly
 * representable cut parameter. Use the entire source strip to certify a
 * miss before requiring an exact edge on the finite plane face. */
std::optional<detail::SplinePlaneFaceCuts> recover_spline_plane_root_strips(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    BoundaryPlaneOptions options,
    const SplinePlaneSectionCurves &unresolved,
    const SplineSurfacePlaneSections &roots,
    size_t max_verification_visits,
    size_t max_cuts)
{
  const size_t visits = unresolved.discovery.visited;
  const size_t coefficients = unresolved.discovery.coefficient_updates;
  const double tolerance = options.tolerance.distance;

  size_t edges = options.max_edges;
  ClipWork work{0, 0, options.max_junction_visits};
  const auto spline_trim = prepare_trim(source, spline_face, support, &chart, edges, tolerance, work);
  const auto trim = prepare_trim(source, plane_face, plane, nullptr, edges, tolerance, work, true);
  const auto wall = bound_trim_outline(
      std::span(trim.borders).first(plane_face.outer.size()), work);
  if (!wall) return {};
  detail::SplinePlaneFaceCuts result;
  result.spline_visits = visits + roots.visited;
  result.spline_coefficient_updates = coefficients + roots.coefficient_updates;
  result.verification_visits = unresolved.verification_visits;
  const auto ruling_axis = detail::axis_aligned_spline_ruling(support);
  const auto borders = std::span(spline_trim.borders).first(spline_face.outer.size());
  if (ruling_axis && *ruling_axis != trim.projection->omitted) {
    bool separated = false;
    // The coordinate along a positive-width ruling has no interior
    // extremum. Bound the actual face using its outer spatial rim and
    // leave room for its verified chart-to-rim correspondence.
    const int coordinate = *ruling_axis;
    const size_t allowance = std::min(work.predicates / 8, size_t(8192));
    ClipWork rim_work{0, 0, allowance};
    try {
      const auto beyond = [&](double limit, int side) {
        return std::ranges::all_of(borders, [&](const TrimBorder &border) {
          return axial_wall_border_within(border, coordinate, limit, side, rim_work);
        });
      };
      separated = beyond(std::nextafter(wall->max[coordinate] + 2 * tolerance, INFINITY), 1) ||
                  beyond(std::nextafter(wall->min[coordinate] - 2 * tolerance, -INFINITY), -1);
      if (!separated) {
        if (const auto roof = bound_trim_outline(borders, rim_work)) {
          const double lower = std::max(roof->min[coordinate], wall->min[coordinate]);
          const double upper = std::min(roof->max[coordinate], wall->max[coordinate]);
          separated = std::nextafter(lower - upper, -INFINITY) > 2 * tolerance;
        }
      }
    }
    catch (const std::runtime_error &) {
      // Other section proofs may need less work than bounding every rim.
    }
    work.visit(allowance - rim_work.predicates);
    if (separated) {
      result.junction_visits = options.max_junction_visits - work.predicates;
      return result;
    }
  }
  const auto outline = bound_trim_outline(borders, work, true);
  if (!outline) return {};
  const bool rounded_rims = std::ranges::any_of(trim.borders, &TrimBorder::rounded_plane_projection);
  const auto misses_trim = [&](const SplinePlaneIsoline &isoline) {
    // Clipping earlier Booleans may have removed part of the spline chart.
    // A support root separated from the entire saved face cannot make a cut.
    work.visit();
    const int axis = isoline.fixed_axis;
    if (std::nextafter(outline->min[axis] - isoline.root.upper, -INFINITY) > uv_tolerance ||
        std::nextafter(isoline.root.lower - outline->max[axis], -INFINITY) > uv_tolerance)
      return true;
    work.visit(support.spline->poles.size());
    const SurfaceDomain strip = spline_root_strip(isoline, chart);
    const auto bounds = bound_surface(*support.spline, strip);
    if (!bounds) {
      return false;
    }
    if (!rounded_rims && disjoint_bounds(*bounds, *wall, tolerance)) {
      return true;
    }
    if (rounded_rims) {
      // The dropped coordinate can differ from the exact plane. The two
      // retained coordinates still bound the projected rim without movement.
      for (const int coordinate : {trim.projection->axis(0), trim.projection->axis(1)}) {
        const double lower = std::max(bounds->min[coordinate], wall->min[coordinate]);
        const double upper = std::min(bounds->max[coordinate], wall->max[coordinate]);
        if (std::nextafter(lower - upper, -INFINITY) > tolerance) {
          return true;
        }
      }
    }
    if (!ruling_axis) {
      return false;
    }
    // The roof and wall can overlap in their full extents but miss at
    // this particular ruling. Only the exact root strip needs checking.
    const int x = trim.projection->axis(0), y = trim.projection->axis(1);
    const SurfaceDomain footprint{{wall->min[x], wall->min[y]}, {wall->max[x], wall->max[y]}};
    size_t boxes = 64;
    const size_t allowance = std::min(work.predicates / 8, size_t(8192));
    size_t trim_work = allowance;
    const bool clear = detail::certify_spline_plane_clearance(
        *support.spline, strip, &spline_trim.classifier, plane,
        {{x, y}, footprint, &trim.classifier}, boxes, trim_work);
    work.visit(allowance - trim_work);
    return clear;
  };
  if (std::all_of(roots.isolines.begin(), roots.isolines.end(), [&](const auto &root) {
        return misses_trim(root) || shared_rounded_isoline_covers_trims(
            source, support, chart, plane, spline_trim, trim, root, tolerance, work);
      }))
  {
    result.junction_visits = options.max_junction_visits - work.predicates;
    return result;
  }
  if (rounded_rims) {
    // The bounds above include the spatial rims. Actual crossings need the
    // mapped-section solver to relate the projected roots to the original edges.
    return {};
  }
  if (result.spline_visits >= options.max_spline_visits ||
      result.spline_coefficient_updates >= options.max_spline_coefficient_updates ||
      result.verification_visits >= max_verification_visits)
  {
    return {};
  }
  auto nearest = intersect_spline_surface_plane(
      support, chart, plane,
      {tolerance, options.max_spline_visits - result.spline_visits,
       options.max_spline_coefficient_updates - result.spline_coefficient_updates, true});
  if (nearest.status != SplinePlaneStatus::Complete ||
      nearest.state != SplinePlaneSectionState::Isolines)
  {
    return {};
  }
  std::erase_if(nearest.isolines, misses_trim);
  if (nearest.isolines.size() == 1 && max_cuts && options.max_events >= 2) {
    const auto &isoline = nearest.isolines.front();
    bool reused = reuse_saved_spline_isoline(source, spline_face, spline_trim, plane_face, plane,
                                            trim, isoline, tolerance, work, result);
    if (!reused && ruling_axis) {
      const size_t allowance = std::min(work.predicates / 4, size_t(32768));
      ClipWork cap_work{0, 0, allowance};
      try {
        reused = reuse_saved_ruling_at_planar_cap(source, spline_face, support, chart, spline_trim,
                                                 plane_face, plane, trim, isoline, *ruling_axis,
                                                 tolerance, cap_work, result);
        if (!reused) {
          reused = reuse_adjacent_ruling_at_planar_cap(
              source, spline_face, support, chart, spline_trim, plane_face, plane, trim, isoline,
              *ruling_axis, tolerance, cap_work, result);
        }
      }
      catch (const std::runtime_error &) {
        // The ordinary clipper can handle other types of planar boundaries.
      }
      work.visit(allowance - cap_work.predicates);
    }
    if (reused) {
      result.spline_visits += nearest.visited;
      result.spline_coefficient_updates += nearest.coefficient_updates;
      result.junction_visits = options.max_junction_visits - work.predicates;
      return result;
    }
  }
  nearest.visited += result.spline_visits;
  nearest.coefficient_updates += result.spline_coefficient_updates;
  auto sections = detail::build_spline_plane_isolines(
      support, plane, std::move(nearest), tolerance,
      max_verification_visits - result.verification_visits);
  if (sections.discovery.status != SplinePlaneStatus::Complete) return {};
  work.visits = options.max_spline_visits - sections.discovery.visited;
  work.coefficients = options.max_spline_coefficient_updates - sections.discovery.coefficient_updates;
  std::optional<std::vector<Crossing>> verified_spline_crossings;
  std::optional<std::vector<Crossing>> verified_plane_crossings;
  bool plane_contains_section = false;
  bool fixed_projection = false;
  for (size_t i = 0; i < sections.curves.size(); ++i) {
    const auto &root = sections.discovery.isolines[i];
    const auto &section = sections.curves[i];
    if (root.root.lower == root.root.upper) {
      continue;
    }
    if (!spline_has_exact_plane_incidence(*section.spatial.spline, plane, work)) {
      return {};
    }
    if (certify_rounded_planar_isoline(
            source, support, root, section, chart, spline_trim, trim, plane, tolerance, work))
    {
      continue;
    }
    if (sections.curves.size() != 1) {
      return {};
    }
    verified_spline_crossings = rounded_isoline_border_crossings(
        support, plane, *trim.projection, chart, spline_trim, root, section, tolerance, work);
    if (!verified_spline_crossings) {
      return {};
    }
    plane_contains_section = planar_trim_contains_rounded_isoline(
        *support.spline, trim, root, section, chart, *verified_spline_crossings, tolerance, work);
    if (!plane_contains_section) {
      if (projected_isoline_is_fixed(
              *support.spline, section, root.fixed_axis, *trim.projection, work))
      {
        // The original and stored section have exactly the same planar
        // trim crossings even when the curve itself is not straight.
        fixed_projection = true;
        continue;
      }
      // The planar border test interpolates between the section endpoints.
      // A curved section is safe here only with whole-section containment.
      if (!affine_rounded_isoline_family(*support.spline, root.fixed_axis, chart, work)) {
        return {};
      }
      const auto ends = rounded_isoline_end_bounds(
          *support.spline, root, section, chart, tolerance, work);
      if (!ends || !rounded_isoline_clip_stable(section, trim, *ends, tolerance, work)) {
        return {};
      }
      verified_plane_crossings = rounded_isoline_planar_crossings(
          support, plane, trim, root, section, tolerance, work);
      if (!verified_plane_crossings) {
        return {};
      }
    }
  }
  sections.discovery.visited = options.max_spline_visits - work.visits;
  sections.discovery.coefficient_updates = options.max_spline_coefficient_updates - work.coefficients;
  sections.verification_visits += result.verification_visits;
  result.junction_visits = options.max_junction_visits - work.predicates;
  options.max_junction_visits = work.predicates;
  try {
    auto clipped = clip_spline_sections(
        source, {&spline_face, &plane_face}, {&support, &plane}, {&chart, nullptr},
        sections, options, max_cuts, plane_contains_section,
        {verified_spline_crossings ? &*verified_spline_crossings : nullptr,
         verified_plane_crossings ? &*verified_plane_crossings : nullptr},
        max_verification_visits - sections.verification_visits);
    clipped.junction_visits += result.junction_visits;
    return clipped;
  }
  catch (const std::runtime_error &) {
    if (!fixed_projection) {
      throw;
    }
    // Allow the general mapped-section proof to try an unresolved border.
    return {};
  }
}

bool diagonal_trim_parameters_exact(const Curve &map, const FaceTrim &trim, ClipWork &work)
{
  const Surface section_line = uv_line_plane(map);
  for (const TrimBorder &border : trim.borders) {
    require(border.map.kind == CurveKind::Line, "Diagonal trim check needs straight chart edges");
    work.visit(2);
    const auto start = detail::exact::line_plane_sign(section_line, border.map, border.edge.start);
    const auto end = detail::exact::line_plane_sign(section_line, border.map, border.edge.end);
    if (!start || !end || (*start == 0 && *end == 0)) return false;
    if (*start && *start == *end) continue;
    const auto hit = detail::isolate_line_plane_root(
        uv_line_plane(border.map), map, [&]() { work.visit(); });
    if (!hit || hit->lower != hit->upper) return false;
  }
  return true;
}

std::optional<SplinePlaneSectionCurve> diagonal_in_chart_axis(
    const SplinePlaneSectionCurve &section, int axis, ClipWork &work)
{
  using namespace detail::exact;
  const Curve &map = section.parameter_curves[0];
  const double scale = std::abs(map.u[axis]);
  const double offset = std::copysign(1., map.u[axis]) * map.origin[axis];
  if (scale == 0 || (scale == 1 && offset == 0)) return {};

  // t_new = offset + scale*t_old. An exact positive affine change of
  // every knot and map preserves geometry and parameter correspondence.
  const auto reparameterize = [&](Curve &curve) {
    if (curve.kind == CurveKind::BSpline) {
      work.visit(curve.spline->poles.size());
      auto data = std::make_shared<RationalBSplineCurve>(*curve.spline);
      for (double &knot : data->knots) {
        work.visit();
        const double transformed = std::fma(scale, knot, offset);
        if (product_sum_sign({{offset}, {scale, knot}, {-transformed}}) != 0) return false;
        knot = transformed;
      }
      curve.spline = std::move(data);
      return true;
    }
    if (curve.kind != CurveKind::Line) return false;
    for (int i = 0; i < 3; ++i) {
      work.visit();
      const auto slope = rounded_ratio({curve.u[i]}, {scale});
      if (!slope || product_sum_sign({{*slope, scale}, {-curve.u[i]}}) != 0) return false;
      const double origin = std::fma(-*slope, offset, curve.origin[i]);
      if (product_sum_sign({{curve.origin[i]}, {-*slope, offset}, {-origin}}) != 0) return false;
      curve.origin[i] = origin;
      curve.u[i] = *slope;
    }
    return true;
  };
  SplinePlaneSectionCurve candidate = section;
  for (double &t : candidate.interval) {
    work.visit();
    const double transformed = std::fma(scale, t, offset);
    if (product_sum_sign({{scale, t}, {offset}, {-transformed}}) != 0) return {};
    t = transformed;
  }
  if (!reparameterize(candidate.spatial) || !reparameterize(candidate.parameter_curves[0]) ||
      !reparameterize(candidate.parameter_curves[1]))
  {
    return {};
  }
  return candidate;
}

std::optional<Expansion> affine_trim_value(const Curve &border, const Curve &map, double t)
{
  if (border.kind == CurveKind::Line) {
    return detail::exact::line_plane_value(uv_line_plane(border), map, t);
  }
  if (!straight_spline(border)) return {};
  const auto &a = border.spline->poles[0], &b = border.spline->poles[1];
  // Use the original two poles so rounding their difference cannot move
  // the affine border used by the trim classifier.
  return detail::exact::product_sum(
      {{b.x, map.origin.y}, {-a.x, map.origin.y}, {-b.x, a.y}, {a.x, a.y},
       {b.x, map.u.y, t}, {-a.x, map.u.y, t}, {-b.y, map.origin.x}, {a.y, map.origin.x},
       {b.y, a.x}, {-a.y, a.x}, {-b.y, map.u.x, t}, {a.y, map.u.x, t}});
}

Curve fit_section_chart_to_joins(const Curve &map,
                                 const FaceTrim &trim,
                                 const SurfaceDomain &chart,
                                 const std::map<double, SectionJoin> &joins,
                                 const Edge &interval,
                                 ClipWork &work)
{
  require(map.kind == CurveKind::Line, "Rounded joins need a straight source chart map");
  const std::array parameters{interval.start, interval.end};
  RationalBSplineCurve result{1, {interval.start, interval.start, interval.end, interval.end},
                             {}, {1, 1}};
  for (double t : parameters) {
    const Vec3 old = evaluate(map, t);
    const auto it = joins.find(t);
    const Vec3 point = it == joins.end() || !it->second.chart ? old : *it->second.chart;
    require(length(point - old) <= uv_tolerance / 16 &&
                point.x >= chart.min[0] && point.x <= chart.max[0] &&
                point.y >= chart.min[1] && point.y <= chart.max[1],
            "Rounded join exceeds the original spline chart");
    result.poles.push_back(point);
  }
  // Both maps are affine on this interval. Preserve the endpoint signs
  // against every trim line and exclude any new crossing along the span.
  const auto sign = [](const Expansion &h) { return h.back() > 0 ? 1 : h.back() < 0 ? -1 : 0; };
  for (const TrimBorder &border : trim.borders) {
    std::array<int, 2> signs;
    std::array<Expansion, 2> heights;
    int anchored = -1;
    for (int i = 0; i < 2; ++i) {
      work.visit();
      const auto old = affine_trim_value(border.map, map, parameters[i]);
      Curve point;
      point.origin = result.poles[i];
      auto updated = affine_trim_value(border.map, point, 0);
      require(bool(old) && bool(updated), "Rounded join needs a proved spline trim side");
      heights[i] = std::move(*updated);
      const auto join = joins.find(parameters[i]);
      if (join != joins.end() && join->second.chart_trim_edge == border.edge.id) {
        // This endpoint was found on the original trim and carries its
        // represented chart coordinates. Its other endpoint is checked below.
        require(anchored < 0, "Both rounded joins meet the same spline trim");
        anchored = i;
        signs[i] = 0;
        continue;
      }
      signs[i] = sign(heights[i]);
      require(sign(*old) == signs[i],
              "Rounded join would cross an original spline trim");
    }
    require(signs[0] * signs[1] >= 0 && (signs[0] || signs[1]),
            "Rounded join cannot prove clearance from an original spline trim");
    if (anchored >= 0) {
      // Bound any crossing caused by rounding the attached coordinates to
      // a short portion adjoining that endpoint. The remaining affine span
      // has the same strict sign as the other endpoint.
      const double length_bound = std::max(1., 2 * length(result.poles[1] - result.poles[0]));
      const double fraction = uv_tolerance / (32 * length_bound);
      Expansion probe = heights[anchored];
      require(fraction > 0 &&
                  detail::exact::accumulate_scaled(probe, heights[anchored], -fraction) &&
                  detail::exact::accumulate_scaled(probe, heights[1 - anchored], fraction) &&
                  sign(probe) == signs[1 - anchored],
              "Rounded crossing cannot be confined to the saved trim endpoint");
    }
  }
  const auto fitted = bspline_curve(result);
  require(bool(fitted), "Could not store the native spline map at its joins");
  return *fitted;
}

/** Reconcile rounded piecewise maps by the original spatial border roots.
 * In a common native parameter the chart difference is affine between knots.
 * Prove exactly one chart crossing in each small spatial-root neighborhood
 * and no other crossing. Both stored maps must evaluate to the same UV point
 * at the proved native contact, so the graph can share its vertex directly. */
bool cut_rounded_piecewise_border(const SplinePlaneSectionCurve &section,
                                  const Edge &interval,
                                  const TrimBorder &border,
                                  const Surface &plane,
                                  double tolerance,
                                  ClipWork &work,
                                  std::vector<Crossing> &hits)
{
  const Curve &map = section.parameter_curves[0];
  if (!map.spline || !border.map.spline || map.spline->degree != 1 ||
      border.map.spline->degree != 1 || !uniform_weights(*map.spline) ||
      !uniform_weights(*border.map.spline) || border.spatial.kind != CurveKind::BSpline)
    return false;
  const auto &a = *map.spline;
  const auto &b = *border.map.spline;
  if (a.poles.size() == 2 && b.poles.size() == 2) return false;
  int ordinate = -1;
  for (int axis = 0; axis < 2; ++axis) {
    const auto x = affine_spline_axis(a, true, axis, work);
    const auto y = affine_spline_axis(b, true, axis, work);
    if (x && y && identity_spline_parameter_map(spline_parameter_map(*x, *y, work), work)) {
      ordinate = 1 - axis;
      break;
    }
  }
  if (ordinate < 0 || !work.visits || !work.coefficients) return false;
  const auto [edge_low, edge_high] = std::minmax(border.edge.start, border.edge.end);
  const double low = std::max(interval.start, edge_low), high = std::min(interval.end, edge_high);
  if (!(low < high)) return false;
  const auto roots = detail::intersect_spline_plane_with_work(
      border.spatial, border.edge, plane, {tolerance, work.visits, work.coefficients, true},
      &work.predicates);
  work.visits -= roots.visited;
  work.coefficients -= roots.coefficient_updates;
  if (roots.status != SplinePlaneStatus::Complete ||
      roots.intersection.state == EdgePlaneState::Coincident)
    return false;

  std::set<double> breaks{low, high};
  for (const auto *spline : {&a, &b}) {
    for (double knot : spline->knots) {
      work.visit();
      if (low < knot && knot < high) breaks.insert(knot);
    }
  }
  std::map<double, double> neighborhoods;
  std::vector<Crossing> proved;
  for (const auto &root : roots.roots) {
    work.visit();
    const double t = root.parameter;
    if (root.tangent || !(low < root.lower && root.upper < high)) return false;
    const Vec3 uv = evaluate(border.map, t);
    if (evaluate(map, t) != uv) return false;
    Crossing hit{t, {border.edge.id, t}};
    if (root.lower == root.upper) {
      const Vec3 point = evaluate(section.spatial, t);
      if (!exact_point(section.spatial, t, point, work) ||
          !exact_point(border.spatial, t, point, work))
        return false;
    }
    else {
      const auto point = detail::canonical_affine_spline_plane_root(
          border.spatial, plane, root, tolerance, work.predicates, &section.spatial);
      if (!point || !plane.id) return false;
      const auto legacy = detail::represented_spline_plane_root(border.spatial, plane, root, tolerance);
      if (legacy && *legacy != *point) return false;
      hit.attachment.rounded_spline_root = RoundedSplinePlaneRoot{
          plane.id, root.lower, root.upper, !legacy};
      hit.represented_point = *point;
    }
    const double radius = 16 * std::numeric_limits<double>::epsilon() * std::max(1., std::abs(t));
    const double left = t - radius, right = t + radius;
    if (!(low < left && left < root.lower && root.upper < right && right < high) ||
        !curve_interval_near_vertex(map, left, right, uv, uv_tolerance, work) ||
        !curve_interval_near_vertex(border.map, left, right, uv, uv_tolerance, work))
      return false;
    const auto next = neighborhoods.lower_bound(left);
    if ((next != neighborhoods.end() && next->first <= right) ||
        (next != neighborhoods.begin() && std::prev(next)->second >= left))
      return false;
    breaks.insert(left);
    breaks.insert(right);
    neighborhoods.emplace(left, right);
    proved.push_back(std::move(hit));
  }
  std::set<double> crossed;
  int previous_sign = 0;
  double previous = low;
  bool pending_zero = false;
  for (double t : breaks) {
    const auto x = exact_spline_position(a, t, work);
    const auto y = exact_spline_position(b, t, work);
    const auto difference = coordinate_difference(x[ordinate], x[3], y[ordinate], y[3], work);
    const int sign = difference.back() > 0 ? 1 : difference.back() < 0 ? -1 : 0;
    if (!sign) {
      const auto after = neighborhoods.upper_bound(t);
      if (pending_zero || after == neighborhoods.begin()) return false;
      const auto guard = std::prev(after);
      if (!(guard->first < t && t < guard->second)) return false;
      pending_zero = true;
      continue;
    }
    if (previous_sign && sign != previous_sign) {
      const auto after = neighborhoods.upper_bound(previous);
      if (after == neighborhoods.begin()) return false;
      const auto guard = std::prev(after);
      if (t > guard->second || !crossed.insert(guard->first).second) return false;
    }
    else if (pending_zero) return false;
    pending_zero = false;
    previous = t;
    previous_sign = sign;
  }
  if (crossed.size() != neighborhoods.size()) return false;
  hits.insert(hits.end(), proved.begin(), proved.end());
  return true;
}

// The complete section is the original straight rim of the spline face.
// If the plane lies entirely to one side of the same line in its own chart,
// both faces already have borders. Only reconcile their finite endpoints.
std::optional<std::vector<IntersectionEvent>> coincident_linear_rim_contacts(
    const Model &source,
    const TrimBorder &native,
    const FaceTrim &planar,
    const Surface &plane,
    double tolerance,
    ClipWork &work)
{
  const Curve &line = native.spatial;
  const Edge &rim = native.edge;
  const auto sign_at = [&](const Surface &surface, const Curve &c, double t) {
    work.visit();
    return detail::exact::line_plane_sign(surface, c, t);
  };
  if (sign_at(plane, line, rim.start) != 0 || sign_at(plane, line, rim.end) != 0) {
    return {};
  }

  Surface fence{0, SurfaceKind::Plane, line.origin, line.u};
  fence.v[planar.projection->omitted] = 1;
  int material_side = 0;
  const TrimBorder *other = nullptr;
  std::set<Id> contacts;
  for (const TrimBorder &border : planar.borders) {
    if (border.spatial.kind != CurveKind::Line) {
      return {};
    }
    const auto a = sign_at(fence, border.spatial, border.edge.start);
    const auto b = sign_at(fence, border.spatial, border.edge.end);
    if (!a || !b) {
      return {};
    }
    if (!*a && !*b) {
      if (other || sign_at(plane, border.spatial, border.edge.start) != 0 ||
          sign_at(plane, border.spatial, border.edge.end) != 0)
      {
        return {};
      }
      other = &border;
      continue;
    }
    if (!*a) {
      contacts.insert(border.edge.vertices[0]);
    }
    if (!*b) {
      contacts.insert(border.edge.vertices[1]);
    }
    for (int sign : {*a, *b}) {
      if (!sign) {
        continue;
      }
      if (material_side && sign != material_side) {
        return {};
      }
      material_side = sign;
    }
  }
  if (!other || !material_side ||
      std::ranges::any_of(contacts, [&](Id id) {
        return id != other->edge.vertices[0] && id != other->edge.vertices[1];
      }))
  {
    return {};
  }

  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(line.u[i]) > std::abs(line.u[axis])) {
      axis = i;
    }
  }
  const auto endpoints = [&](const TrimBorder &border) -> std::optional<std::array<const Vertex *, 2>> {
    const Edge &edge = border.edge;
    std::array<const Vertex *, 2> ends;
    for (int i = 0; i < 2; ++i) {
      ends[i] = vertex(source, edge.vertices[i]);
      if (!exact_point(border.spatial, end_parameter(edge, i), ends[i]->position, work)) {
        return {};
      }
    }
    if (ends[1]->position[axis] < ends[0]->position[axis]) {
      std::swap(ends[0], ends[1]);
    }
    return ends;
  };
  const auto a = endpoints(native), b = endpoints(*other);
  if (!a || !b) {
    return {};
  }
  const Vertex *first = (*a)[0]->position[axis] < (*b)[0]->position[axis] ? (*b)[0] : (*a)[0];
  const Vertex *last = (*a)[1]->position[axis] < (*b)[1]->position[axis] ? (*a)[1] : (*b)[1];
  std::vector<IntersectionEvent> events;
  if (first->position[axis] >= last->position[axis]) {
    return events;
  }
  for (const Vertex *point : {first, last}) {
    IntersectionEvent event{Id(events.size() + 1), point->position, {}, point->id, true};
    for (const TrimBorder *border : {&native, other}) {
      work.visit();
      const auto attachment = detail::exact_line_point_parameter(
          border->spatial, border->edge, point->position, tolerance);
      if (!attachment) {
        return {};
      }
      event.attachments.push_back({border->edge.id, attachment->parameter, attachment->rounded});
    }
    events.push_back(std::move(event));
  }
  return events;
}

detail::SplinePlaneFaceCuts clip_spline_sections(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<const SurfaceDomain *, 2> &charts,
    const SplinePlaneSectionCurves &sections,
    BoundaryPlaneOptions options,
    size_t max_cuts,
    bool spline_trim_inside_plane,
    VerifiedSectionTrims verified,
    size_t join_verification_visits,
    bool allow_rounded_plane_projection)
{
  if (sections.discovery.status != SplinePlaneStatus::Complete) {
    throw std::runtime_error(sections.discovery.message);
  }
  require(sections.discovery.state != SplinePlaneSectionState::Coincident,
          "Coincident spline faces need a separate overlap decision");
  const double tolerance = options.tolerance.distance;
  size_t left = options.max_edges;
  ClipWork work{options.max_spline_visits-sections.discovery.visited,
                options.max_spline_coefficient_updates-sections.discovery.coefficient_updates,
                options.max_junction_visits};
  // Check that the searched chart covers the whole spline face even when
  // its support is separated from the plane.
  auto spline_trim = prepare_trim(source, *faces[0], *supports[0], charts[0], left,
                                  tolerance, work);
  detail::SplinePlaneFaceCuts result;
  result.spline_visits = sections.discovery.visited;
  result.spline_coefficient_updates = sections.discovery.coefficient_updates;
  result.verification_visits = sections.verification_visits;
  if (sections.curves.empty()) {
    // An isolated contact never splits the interior of the spline face.
    // Actual shared rim cuts are collected by their own face pairs.
    if (charts[1]) {
      prepare_trim(source, *faces[1], *supports[1], charts[1], left, tolerance, work);
    }
    result.junction_visits = options.max_junction_visits - work.predicates;
    return result;
  }
  const std::array trims{
      std::move(spline_trim),
      prepare_trim(source, *faces[1], *supports[1], charts[1], left, tolerance, work,
                   allow_rounded_plane_projection)};
  if (auto rim = collect_spline_cap_rim(
          source, faces, supports, trims, sections, options, max_cuts, work))
  {
    rim->spline_visits = result.spline_visits;
    rim->spline_coefficient_updates = result.spline_coefficient_updates;
    rim->verification_visits = result.verification_visits;
    rim->junction_visits = options.max_junction_visits - work.predicates;
    return std::move(*rim);
  }
  const auto &projection = trims[1].projection;
  const bool saved_affine_trims = projection && has_affine_spline_trims(trims[0]);
  const bool planar_diagonal = projection &&
                               sections.discovery.state == SplinePlaneSectionState::Diagonal;
  const bool planar_isolines = projection &&
                               sections.discovery.state == SplinePlaneSectionState::Isolines;
  bool chart_bounds_attempted = false;
  std::optional<SurfaceBounds> chart_bounds;
  std::optional<SurfaceBounds> planar_bounds;
  auto &events = result.events;
  auto &cuts = result.cuts;
  size_t crossing_count = 0;
  for (size_t section_index = 0; section_index < sections.curves.size(); ++section_index) {
    const auto &original = sections.curves[section_index];
    const auto *isoline = sections.discovery.state == SplinePlaneSectionState::Isolines ?
                              &sections.discovery.isolines[section_index] : nullptr;
    const auto *root = isoline ? &isoline->root : nullptr;
    if (root && root->lower == root->upper &&
        shared_rims_cover_section(trims, original, *isoline, *supports[1], work))
    {
      continue;
    }
    if (projection && root && root->lower == root->upper && verified.coplanar_edges) {
      std::vector<const TrimBorder *> rims;
      const int fixed = isoline->fixed_axis;
      for (const TrimBorder &border : trims[0].borders) {
        work.visit();
        if (!verified.coplanar_edges->contains(border.edge.id)) {
          continue;
        }
        const bool in_plane = border.spatial.kind == CurveKind::Line ?
            detail::exact::line_plane_sign(*supports[1], border.spatial, border.edge.start) == 0 &&
            detail::exact::line_plane_sign(*supports[1], border.spatial, border.edge.end) == 0 :
            border.spatial.kind == CurveKind::BSpline && border.spatial.spline &&
                spline_has_exact_plane_incidence(*border.spatial.spline, *supports[1], work);
        const Curve &uv = border.map;
        const bool isoline_map = uv.kind == CurveKind::Line ?
                                     uv.origin[fixed] == root->parameter && uv.u[fixed] == 0 :
                                     uv.kind == CurveKind::BSpline && uv.spline &&
                                         std::ranges::all_of(uv.spline->poles, [&](Vec3 pole) {
                                           work.visit();
                                           return pole[fixed] == root->parameter;
                                         });
        if (isoline_map && in_plane) {
          rims.push_back(&border);
        }
      }
      if (trim_has_only_isoline_borders(trims[0], rims, *isoline, work)) {
        // Every finite contact in this section lies on a rim already
        // examined by the complete coplanar interface.
        continue;
      }
    }
    if (projection && root && root->lower == root->upper && original.spline_uv_error == 0) {
      const size_t allowance = std::min(work.predicates / 4, size_t(65536));
      ClipWork proof{0, 0, allowance};
      bool clear = false;
      try {
        clear = split_isoline_rims_clear(source, trims, *supports[0], *isoline, tolerance, proof) ||
                finite_isoline_rims_clear_planar_trim(
                    source, trims, *supports[0], *isoline, tolerance, proof);
      }
      catch (const std::runtime_error &) {
        // Keep ordinary clipping available when the optional proof runs out of work.
      }
      work.visit(allowance - proof.predicates);
      if (clear) {
        continue;
      }
    }
    std::optional<SplinePlaneSectionCurve> reparameterized;
    const TrimBorder *native_linear_border = nullptr;
    bool existing_borders = false;
    if (planar_diagonal && original.parameter_curves[0].kind == CurveKind::Line &&
        std::all_of(trims[0].borders.begin(), trims[0].borders.end(),
                    [](const TrimBorder &border) { return border.map.kind == CurveKind::Line; }) &&
        !diagonal_trim_parameters_exact(original.parameter_curves[0], trims[0], work))
    {
      for (int axis = 0; axis < 2; ++axis) {
        auto candidate = diagonal_in_chart_axis(original, axis, work);
        if (candidate && diagonal_trim_parameters_exact(candidate->parameter_curves[0],
                                                        trims[0], work))
        {
          reparameterized = std::move(candidate);
          break;
        }
      }
    }
    if (projection && root && root->lower == root->upper &&
        original.spline_uv_error == 0 && straight_spline(original.spatial) &&
        original.parameter_curves[0].kind == CurveKind::Line && !verified.spline && !verified.plane)
    {
      // The exact isoline and an original straight trim can have different
      // parameter scales. Matching both endpoints in space and in the chart
      // proves equality over the full affine span. Clip on the original edge
      // parameter so the other face can reuse the very same splits.
      const int fixed = isoline->fixed_axis;
      for (const TrimBorder &border : trims[0].borders) {
        work.visit();
        if (border.spatial.kind != CurveKind::Line || border.map.kind != CurveKind::Line ||
            border.map.origin[fixed] != root->parameter || border.map.u[fixed] != 0)
        {
          continue;
        }
        const auto [lo, hi] = std::minmax(border.edge.start, border.edge.end);
        const auto point = [&](double t, double saved) -> std::optional<Vec3> {
          const Vec3 spatial = evaluate(original.spatial, t);
          const Vec3 uv = evaluate(original.parameter_curves[0], t);
          if (exact_point(original.spatial, t, spatial, work) &&
              exact_point(border.spatial, saved, spatial, work) &&
              exact_point(original.parameter_curves[0], t, uv, work) &&
              exact_point(border.map, saved, uv, work))
          {
            return spatial;
          }
          return {};
        };
        for (const auto &[start, end] : {original.interval,
                                        std::array{original.interval[1], original.interval[0]}})
        {
          const auto first = point(start, lo), last = point(end, hi);
          if (!first || !last) {
            continue;
          }
          if (trim_has_only_isoline_border(trims[0], border, *isoline, work)) {
            if (auto contacts = coincident_linear_rim_contacts(
                    source, border, trims[1], *supports[1], tolerance, work))
            {
              require(contacts->size() <= options.max_events - crossing_count,
                      "Spline face pair exceeded its crossing budget");
              crossing_count += contacts->size();
              for (IntersectionEvent &event : *contacts) {
                event.id = Id(events.size() + 1);
                events.push_back(std::move(event));
              }
              existing_borders = true;
              break;
            }
          }
          if (original.tangent) {
            break;
          }
          require(!native_linear_border, "Spline section matches more than one original line");
          const auto spatial = bspline_curve({1, {lo, lo, hi, hi}, {*first, *last}, {1, 1}});
          require(bool(spatial), "Could not store the section in its native border parameter");
          Curve plane_map = border.spatial;
          plane_map.origin = projection->project(plane_map.origin);
          plane_map.u = projection->project(plane_map.u);
          reparameterized = SplinePlaneSectionCurve{{lo, hi}, false, *spatial,
                                                    {border.map, std::move(plane_map)}};
          native_linear_border = &border;
          break;
        }
        if (existing_borders) {
          break;
        }
      }
    }
    if (existing_borders) {
      continue;
    }
    if (!chart_bounds_attempted && (planar_diagonal || planar_isolines)) {
      chart_bounds_attempted = true;
      chart_bounds = bound_trim_outline(
          std::span(trims[0].borders).first(faces[0]->outer.size()), work, true);
    }
    const auto &section = reparameterized ? *reparameterized : original;
    const bool exact_chart = section.spline_uv_error == 0 && (!root || root->lower == root->upper);
    const auto rounded_chart = root && root->lower != root->upper && !root->tangent &&
                                       section.spline_uv_error == 0 && projection ?
        std::optional(RoundedSectionChart{
            *isoline, *supports[0], *supports[1], section.parameter_curves[0]}) : std::nullopt;
    auto section_chart = chart_bounds && exact_chart ?
        std::optional(SectionChartBounds{
            section.parameter_curves[0], *chart_bounds, root ? supports[0] : nullptr}) : std::nullopt;
    if (section_chart) {
      const auto bounds = bound_trim_curve(
          section_chart->map, section.interval[0], section.interval[1], work);
      if (bounds && disjoint_bounds(*bounds, section_chart->bounds, uv_tolerance)) {
        continue;
      }
    }
    require(section.spatial.spline->degree <= detail::max_exact_spline_degree,
            "Spline section exceeds the exact trim degree limit");
    auto contact = TangentMaterialContact::Unproved;
    if (projection) {
      if (!spline_has_exact_plane_incidence(*section.spatial.spline, *supports[1], work)) {
        if (!planar_bounds) {
          planar_bounds = bound_trim_outline(
              std::span(trims[1].borders).first(faces[1]->outer.size()), work);
        }
        const auto bounds = bound_trim_curve(
            section.spatial, section.interval[0], section.interval[1], work);
        // Reject a rounded section unless its whole native interval clears
        // the face, including the verified mapping error and a contact band.
        const double clearance = std::nextafter(2 * tolerance, INFINITY);
        if (bounds &&
            ((planar_bounds && disjoint_bounds(*bounds, *planar_bounds, clearance)) ||
             section_matches_planar_trim(section.spatial, section.interval, *bounds, trims[1],
                                         tolerance, /*inside=*/false, work)))
        {
          continue;
        }
        // The exact fixed chart root proves the original section is on the
        // plane. Use that section for trim decisions. The stored spline maps
        // were verified against both supports over the whole interval.
        require(section_chart && section_chart->isoline_support && !section.tangent,
                "Spline control points need exact plane incidence");
        section_chart->clip_original_isoline = true;
      }
      if (section.tangent) {
        contact = spline_plane_tangent_contact(*faces[0], *faces[1], *supports[0]->spline,
                                                *supports[1], sections.discovery, *projection, work);
        if (contact == TangentMaterialContact::External) continue;
      }
    }
    std::array<double, 2> range = section.interval;
    const TrimBorder *native = native_linear_border;
    if (verified.proved_native_rim) {
      const auto found = std::ranges::find_if(trims[0].borders, [&](const TrimBorder &border) {
        return border.edge.id == verified.proved_native_rim;
      });
      require(found != trims[0].borders.end(), "Proved section lost its original rim");
      native = &*found;
    }

    if (!native && projection && root && root->lower == root->upper && !section.tangent) {
      const Curve &map = section.parameter_curves[0];
      const auto &section_data = *section.spatial.spline;
      for (const TrimBorder &border : trims[0].borders) {
        work.visit();
        const auto [first, last] = std::minmax(border.edge.start, border.edge.end);
        if (first < section.interval[0] || last > section.interval[1] || map.kind != CurveKind::Line ||
            border.map.kind != CurveKind::Line || border.spatial.kind != CurveKind::BSpline)
        {
          continue;
        }
        const auto &border_data = *border.spatial.spline;
        work.visit(section_data.knots.size() + section_data.poles.size() + section_data.weights.size());
        if (section_data.degree != border_data.degree || section_data.knots != border_data.knots ||
            section_data.poles != border_data.poles || section_data.weights != border_data.weights)
        {
          continue;
        }
        // The whole section and the original border traverse the same UV
        // interval in the same native parameters.
        const auto agrees = [&](double t) {
          const Vec3 uv = evaluate(map, t);
          return exact_point(map, t, uv, work) && exact_point(border.map, t, uv, work);
        };
        const bool full = first == section.interval[0] && last == section.interval[1];
        if (agrees(first) && agrees(last) &&
            (full || trim_has_only_isoline_border(trims[0], border, *isoline, work)))
        {
          require(!native, "Spline section matches more than one native border");
          native = &border;
          range = {first, last};
        }
      }
    }
    const auto native_bounds = native ? bound_trim_curve(native->spatial, native->edge.start,
                                                          native->edge.end, work) :
                                        std::nullopt;
    const bool native_fully_inside =
        native_bounds && planar_trim_contains_bounds(trims[1], *native_bounds, tolerance, work);
    const Edge interval{0, 0, {}, range[0], range[1]};
    std::optional<SurfaceBounds> active_section_bounds;
    if (section_chart && section_chart->isoline_support && !native_fully_inside &&
        !spline_trim_inside_plane)
    {
      const int along = 1 - isoline->fixed_axis;
      const Curve &map = section_chart->map;
      if (map.kind == CurveKind::Line && map.origin[along] == 0 && map.u[along] == 1) {
        // This chart coordinate is the section parameter. The outer trim
        // bounds it on the retained face. Enclose both the original isoline
        // and its stored approximation over that interval.
        auto strip = spline_root_strip(*isoline, *charts[0]);
        strip.min[along] = std::max(
            range[0],
            std::nextafter(chart_bounds->min[along] - uv_tolerance, -INFINITY));
        strip.max[along] = std::min(
            range[1],
            std::nextafter(chart_bounds->max[along] + uv_tolerance, INFINITY));
        if (strip.min[along] < strip.max[along] &&
            (strip.min[along] > range[0] || strip.max[along] < range[1]))
        {
          const auto &spline = *supports[0]->spline;
          work.visit(spline.poles.size());
          const auto original = bound_surface(spline, strip);
          const auto stored = bound_trim_curve(
              section.spatial, strip.min[along], strip.max[along], work);
          if (original && stored) {
            active_section_bounds = *original;
            for (int axis = 0; axis < 3; ++axis) {
              active_section_bounds->min[axis] = std::min(original->min[axis], stored->min[axis]);
              active_section_bounds->max[axis] = std::max(original->max[axis], stored->max[axis]);
            }
          }
        }
      }
    }
    std::map<double, std::vector<EdgeIntersectionParameter>> borders;
    std::map<double, SectionJoin> join_points;
    std::map<double, Vec3> represented_points;
    std::map<double, std::array<double, 2>> section_parameter_brackets;
    for (size_t side = 0; side < trims.size(); ++side) {
      if ((side == 0 && native) || (side == 1 && spline_trim_inside_plane) ||
          native_fully_inside)
        continue;
      std::vector<Crossing> hits;
      const auto *verified_hits = side == 0 ? verified.spline : verified.plane;
      const auto outline = verified_hits ? std::span<const TrimBorder>() :
                                          std::span<const TrimBorder>(trims[side].borders);
      if (verified_hits) {
        require(verified_hits->size() <= options.max_events - crossing_count,
                "Spline face pair exceeded its crossing budget");
        hits = *verified_hits;
      }
      for (const auto &border : outline) {
        if (charts[side]) {
          const size_t first_hit = hits.size();
          const bool proved_spatial = side == 0 && projection &&
              cut_rounded_piecewise_border(section, interval, border, *supports[1], tolerance,
                                           work, hits);
          if (!proved_spatial) {
            if (side == 0 && saved_affine_trims && root && root->lower != root->upper) {
              require(cut_saved_rounded_isoline_border(border,
                          sections.discovery.isolines[section_index], section, *supports[1],
                          tolerance, work, hits),
                      "Rounded section could not prove its saved roof trim crossing");
            }
            else {
              cut_spline_chart_border(source, *supports[side], projection ? supports[1] : nullptr,
                                      isoline, border, section, section.parameter_curves[side], interval,
                                      tolerance, work, hits,
                                      planar_diagonal && side == 0 ? &trims[1] : nullptr);
            }
            if (side == 0 && section.spline_uv_error > 0) {
              verify_rounded_section_border(border, *supports[1], std::span(hits).subspan(first_hit),
                                            work);
            }
          }
          if (projection && root && root->lower != root->upper && !saved_affine_trims) {
            for (auto &hit : std::span(hits).subspan(first_hit)) {
              if (hit.saved_section_root) {
                const auto &saved = *hit.saved_section_root;
                require(saved.parameter == root->parameter && saved.lower == root->lower &&
                            saved.upper == root->upper && !saved.tangent,
                        "Saved spline border disagrees with its original chart root");
                continue;
              }
              require(hit.attachment.parameter == root->parameter &&
                          detail::represented_spline_plane_root(
                              border.spatial, *supports[1], *root, tolerance) ==
                              evaluate(section.spatial, hit.parameter),
                      "Rounded spline section has no shared stored border endpoint");
              hit.attachment.rounded_spline_root = RoundedSplinePlaneRoot{
                  supports[1]->id, root->lower, root->upper};
            }
          }
        }
        else {
          work.visit();
          if (active_section_bounds) {
            // Only a finite border on the retained part of the spline face
            // can make a trim crossing. Its carrier may intersect portions
            // of the underlying surface removed by a previous Boolean.
            const auto bounds = bound_trim_curve(
                border.spatial, border.edge.start, border.edge.end, work);
            if (bounds && disjoint_bounds(*active_section_bounds, *bounds, tolerance)) {
              continue;
            }
          }
          if (border.spatial.kind == CurveKind::BSpline) {
            if (section_chart && section_chart->clip_original_isoline) {
              // The verification tolerance bounds the displacement of the
              // entire stored curve from its original section.
              require(spline_trims_clear(section.spatial, interval, border.spatial, border.edge,
                                         std::nextafter(2 * tolerance, INFINITY), work),
                      "Original isoline may contact a curved wall border");
            }
            else {
              require(cut_planar_spline_border(source, border, section.spatial, interval, *projection,
                                              tolerance, work, hits) ||
                          spline_trims_clear(section.spatial, interval, border.spatial, border.edge,
                                             tolerance, work),
                      "New spline section may contact an existing planar spline border");
            }
          }
          else if (border.spatial.kind == CurveKind::Line) {
            cut_plane_border(border.edge, border.spatial, section.spatial, interval,
                             *projection, tolerance, work, hits,
                             /*allow_rounded=*/true, /*allow_rounded_section=*/true,
                             section_chart ? &*section_chart : nullptr,
                             rounded_chart ? &*rounded_chart : nullptr,
                             &source);
          }
          else {
            require(spline_trims_clear(section.spatial, interval, border.spatial, border.edge,
                                       tolerance, work),
                    "New spline section may contact an existing curved planar border");
          }
        }
        require(hits.size() <= options.max_events - crossing_count,
                "Spline face pair exceeded its crossing budget");
      }
      crossing_count += hits.size();
      struct ChartCrossings {
        std::vector<EdgeIntersectionParameter> attachments;
        Id corner = 0;
      };
      std::map<double, ChartCrossings> own;
      for (const auto &hit : hits) {
        if (hit.section_parameter_bracket) {
          const auto [first, inserted] = section_parameter_brackets.emplace(
              hit.parameter, *hit.section_parameter_bracket);
          require(inserted || first->second == *hit.section_parameter_bracket,
                  "Rounded section split has conflicting root brackets");
        }
        if (hit.represented_point) {
          const auto [found, inserted] = represented_points.emplace(hit.parameter, *hit.represented_point);
          require(inserted || found->second == *hit.represented_point,
                  "Rounded border roots disagree on their shared point");
        }
        auto &local = own[hit.parameter];
        auto &attachments = local.attachments;
        if (!attachments.empty()) {
          const Edge &new_edge = *edge(source, hit.attachment.edge);
          bool shared_vertex = false;
          for (const auto &old : attachments) {
            const Edge &old_edge = *edge(source, old.edge);
            for (int i = 0; i < 2; ++i) for (int j = 0; j < 2; ++j) {
              if (old_edge.vertices[i] != new_edge.vertices[j] ||
                  old.parameter != end_parameter(old_edge, i) ||
                  hit.attachment.parameter != end_parameter(new_edge, j))
                continue;
              const Vec3 position = vertex(source, old_edge.vertices[i])->position;
              const Id id = old_edge.vertices[i];
              shared_vertex |= (hit.chart_corner == id && local.corner == id) ||
                               (exact_point(*curve(source, old_edge.curve), old.parameter,
                                            position, work) &&
                                exact_point(*curve(source, new_edge.curve), hit.attachment.parameter,
                                            position, work) &&
                                exact_point(section.spatial, hit.parameter, position, work));
            }
          }
          require(shared_vertex, "Trim crossings do not prove one shared corner");
        }
        if (hit.chart_corner) {
          local.corner = hit.chart_corner;
        }
        attachments.push_back(hit.attachment);
        auto &joined = borders[hit.parameter];
        if (hit.join) {
          require(joined.empty() && join_points.emplace(hit.parameter, *hit.join).second,
                  "Rounded join point conflicts with another trim crossing");
        }
        if (side == 1 && !joined.empty()) {
          const Vec3 p = evaluate(section.spatial, hit.parameter);
          const auto agrees = [&](const EdgeIntersectionParameter &attachment) {
            const Edge &attached = *edge(source, attachment.edge);
            const Curve &spatial = *curve(source, attached.curve);
            if (attachment.rounded_line_point) {
              work.visit();
              return detail::rounded_line_point_parameter(spatial, attached, p, tolerance) ==
                     attachment.parameter;
            }
            return exact_point(spatial, attachment.parameter, p, work) ||
                   exact_saved_line_endpoint(source, attached, spatial, attachment.parameter,
                                             p, tolerance, work);
          };
          require(exact_point(section.spatial, hit.parameter, p, work) && agrees(joined.front()) &&
                      agrees(hit.attachment),
                  "Both trim edges must prove the same spatial endpoint");
        }
        joined.push_back(hit.attachment);
      }
    }
    std::map<double,Id> event_ids;
    auto endpoint = [&](double t) -> Id {
      const auto found = event_ids.find(t);
      if (found != event_ids.end()) return found->second;
      const Id id = events.size()+1;
      if (native) {
        const Edge &e = native->edge;
        const Id v = t == e.start ? e.vertices[0] : t == e.end ? e.vertices[1] : 0;
        const auto joined = join_points.find(t);
        const auto represented = represented_points.find(t);
        const Vec3 point = v ? vertex(source, v)->position :
                           joined != join_points.end() ? joined->second.position :
                           represented != represented_points.end() ? represented->second :
                                                                      evaluate(section.spatial, t);
        const bool saved_endpoint = v && range != section.interval && !borders.contains(t) &&
            curve_interval_near_vertex(native->spatial, t, t, point, tolerance / 16, work);
        bool original_point = saved_endpoint || exact_point(native->spatial, t, point, work);
        bool rounded = false;
        if (!original_point && native->spatial.kind == CurveKind::Line) {
          work.visit();
          if (v) {
            original_point = detail::matches_rounded_line_endpoint(native->spatial, point, t, tolerance);
          }
          else {
            rounded = detail::rounded_line_point_parameter(native->spatial, e, point, tolerance) == t;
          }
        }
        require((original_point || rounded) && (v || borders.contains(t)),
                "Spline border section needs an exact original endpoint or split");
        require(crossing_count < options.max_events, "Spline face pair exceeded its crossing budget");
        ++crossing_count;
        auto &attachments = borders[t];
        for (EdgeIntersectionParameter &attachment : attachments) {
          if (!attachment.rounded_line_spline) {
            continue;
          }
          // This event now has an independently proved Cartesian point on
          // the native section. Prove that same point on the opposing line
          // before combining their attachments in the graph.
          work.visit();
          const Edge &opposing = *edge(source, attachment.edge);
          const auto hit = detail::exact_line_point_parameter(
              *curve(source, opposing.curve), opposing, point, tolerance);
          require(hit && hit->parameter == attachment.parameter,
                  "Native section joint needs a common exact line point");
          attachment.rounded_line_point = hit->rounded;
          attachment.rounded_line_spline.reset();
        }
        attachments.push_back({e.id, t, rounded});
        events.push_back({id, point, attachments, v});
      }
      else {
        require(borders.contains(t),"Retained section ends at an artificial chart boundary");
        const auto join = join_points.find(t);
        const auto rounded = represented_points.find(t);
        const Vec3 point = join != join_points.end() ? join->second.position :
            rounded != represented_points.end() ? rounded->second : evaluate(section.spatial, t);
        events.push_back({id,point,borders.at(t)});
      }
      event_ids.emplace(t,id);
      return id;
    };
    std::vector<double> stops{range[0]};
    for (const auto &[t,attachment] : borders) {
      if (t > range[0] && t < range[1]) stops.push_back(t);
    }
    stops.push_back(range[1]);
    double previous_crossing = -INFINITY;
    for (double stop : stops) {
      const auto joined = join_points.find(stop);
      auto bracket = joined != join_points.end() && joined->second.planar_crossing ?
                         *joined->second.planar_crossing : std::array{stop, stop};
      const auto isolated = section_parameter_brackets.find(stop);
      if (isolated != section_parameter_brackets.end()) {
        bracket[0] = std::min(bracket[0], isolated->second[0]);
        bracket[1] = std::max(bracket[1], isolated->second[1]);
      }
      require(previous_crossing < bracket[0], "Rounded planar rim crossings overlap");
      previous_crossing = bracket[1];
    }
    const auto classify_at = [&](size_t side, double t) {
      Vec3 point = evaluate(section.parameter_curves[side], t);
      double band = uv_tolerance;
      if (side == 0 && section.spline_uv_error > 0) {
        band = std::nextafter(band + section.spline_uv_error, INFINITY);
      }
      if (side == 1 && section_chart && section_chart->clip_original_isoline) {
        const Vec3 uv = evaluate(section_chart->map, t);
        const auto original = detail::exact_spline_chart_point(
            *section_chart->isoline_support->spline, uv, [&]() { work.visit(); });
        require(bool(original), "Could not evaluate the original section in the wall chart");
        for (int axis = 0; axis < 2; ++axis) {
          const auto coord = detail::exact::rounded_ratio((*original)[projection->axis(axis)],
                                                          (*original)[3]);
          require(bool(coord), "Original wall chart sample could not be represented");
          point[axis] = *coord;
          band = std::max({band, *coord - std::nextafter(*coord, -INFINITY),
                           std::nextafter(*coord, INFINITY) - *coord});
        }
      }
      else if (side == 1 && projection) {
        const auto bounds = bound_curve(section.spatial, t, t);
        require(bool(bounds), "Planar trim witness is not bounded");
        const Vec3 low = projection->project(bounds->min), high = projection->project(bounds->max);
        point = {std::midpoint(low.x, high.x), std::midpoint(low.y, high.y), 0};
        const double radius = std::nextafter(
            std::max({point.x - low.x, high.x - point.x, point.y - low.y, high.y - point.y}),
            INFINITY);
        band = std::max(uv_tolerance, radius);
      }
      require(work.predicates > 0, "Spline face pair exhausted trim queries");
      auto location = trims[side].classifier.classify({point.x, point.y}, band, work.predicates);
      work.predicates -= location.visited;
      if (location.status == UVArrangementStatus::Uncertain && side == 0 && root &&
          !section.tangent && work.predicates)
      {
        // An isoline fixes one chart coordinate. Its root bracket encloses
        // the original cut, including when the stored parameter was rounded.
        // Decide membership only if the entire bracket clears every trim.
        SurfaceUV minimum{point.x, point.y}, maximum = minimum;
        minimum[isoline->fixed_axis] = root->lower;
        maximum[isoline->fixed_axis] = root->upper;
        location = trims[0].classifier.classify_enclosure(minimum, maximum, work.predicates);
        work.predicates -= location.visited;
      }
      return location;
    };
    const auto require_tangent_clear = [&](double t) {
      for (size_t side = 0; side < trims.size(); ++side) {
        const auto location = classify_at(side, t);
        if (location.status == UVArrangementStatus::Success && !location.inside) {
          return;
        }
        require(location.status == UVArrangementStatus::Success ||
                    location.status == UVArrangementStatus::Uncertain,
                location.message.c_str());
      }
      throw std::runtime_error("Tangent spline sections need a contact decision");
    };
    for (size_t j = 1; j < stops.size(); ++j) {
      const double a = stops[j-1], b = stops[j], mid = std::midpoint(a,b);
      require(mid > a && mid < b,"Spline section interval ordering is unresolved");
      work.visit();
      if (section.tangent && contact != TangentMaterialContact::Overlapping) {
        require_tangent_clear(mid);
        continue;
      }
      bool inside = true;
      for (size_t side = 0; side < trims.size() && inside; ++side) {
        if ((side == 0 && native) || (side == 1 && spline_trim_inside_plane) ||
            native_fully_inside)
          continue;
        const auto location = classify_at(side, mid);
        if (location.status != UVArrangementStatus::Success) {
          throw std::runtime_error("Spline section trim classification: "+location.message);
        }
        inside &= location.inside;
      }
      if (!inside) continue;
      require(cuts.size() < max_cuts,"Spline face pair exhausted its retained cut budget");
      const Id first = endpoint(a), last = endpoint(b);
      if (native) {
        const Edge &edge = native->edge;
        const bool forward = edge.start < edge.end;
        const Edge trim{0, 0, {}, forward ? a : b, forward ? b : a};
        const auto plane_map = verified.proved_native_rim ?
                                   std::optional(section.parameter_curves[1]) :
                                   planar_parameter_curve(native->spatial, trim, *supports[1], tolerance);
        require(bool(plane_map), "Spline border section could not map to the plane");
        const Coedge &original = *native->original;
        cuts.push_back({Id(cuts.size()+1), native->spatial, trim.start, trim.end,
                        forward ? first : last, forward ? last : first,
                        {{faces[0]->id, original.reversed, original.parameter_curve,
                          original.parameter_tolerance, true},
                         {faces[1]->id, false, std::make_shared<const Curve>(*plane_map), tolerance}},
                        edge.id});
        continue;
      }
      Curve spatial = section.spatial;
      Curve spline_map = section.parameter_curves[0];
      Curve plane_map = section.parameter_curves[1];
      const auto left = join_points.find(a), right = join_points.find(b);
      if (left != join_points.end() || right != join_points.end()) {
        require(charts[0] && join_verification_visits, "Rounded join exhausted map verification");
        const Edge active{0, 0, {}, a, b};
        const bool fit_spatial = (left != join_points.end() && !left->second.chart) ||
                                 (right != join_points.end() && !right->second.chart);
        if (fit_spatial) {
          const Vec3 start = events[first - 1].position, end = events[last - 1].position;
          const bool preserve_spline = (left != join_points.end() && left->second.preserve_spline) ||
                                       (right != join_points.end() && right->second.preserve_spline);
          const auto fitted = preserve_spline ?
                                  refit_planar_section_span(
                                      spatial, active, *supports[1], start, end, tolerance, work) :
                                  bspline_curve({1, {a, a, b, b}, {start, end}, {1, 1}});
          require(bool(fitted), "Could not store the rounded roof section between its endpoints");
          const auto bounds = bound_trim_curve(*fitted, a, b, work);
          const bool on_rim = (left != join_points.end() && left->second.planar_crossing) ||
                              (right != join_points.end() && right->second.planar_crossing);
          require(projection && bounds &&
                      spline_has_exact_plane_incidence(*fitted->spline, *supports[1], work) &&
                      (on_rim ? refitted_section_inside_planar_trim(
                                    *fitted, active, trims[1], {&events[first - 1], &events[last - 1]},
                                    tolerance, work) :
                                planar_trim_contains_bounds(trims[1], *bounds, tolerance, work)),
                  "Rounded roof section escaped the cutter trim or its verified endpoints");
          const auto mapped = planar_parameter_curve(*fitted, active, *supports[1], tolerance);
          require(bool(mapped), "Could not map the rounded roof section onto the cutter");
          spatial = *fitted;
          plane_map = *mapped;
        }
        else {
          spline_map = fit_section_chart_to_joins(
              spline_map, trims[0], *charts[0], join_points, active, work);
        }
        const auto proof = check_parameter_curve(spatial, spline_map, *supports[0], active,
                                                  tolerance / 4, nullptr, nullptr,
                                                  join_verification_visits);
        join_verification_visits -= proof.visited;
        result.verification_visits += proof.visited;
        require(proof.status == ParameterCurveStatus::Verified,
                "Rounded join could not verify correspondence with the original roof");
      }
      cuts.push_back({Id(cuts.size()+1),std::move(spatial),a,b,first,last,
          {{faces[0]->id,false,std::make_shared<const Curve>(std::move(spline_map)),tolerance},
           {faces[1]->id,false,std::make_shared<const Curve>(std::move(plane_map)),tolerance}}});
    }
    if (section.tangent) {
      // Retained intervals account for their endpoints. A separate shared
      // point still needs its own contact decision.
      for (double t : stops) {
        if (event_ids.contains(t)) continue;
        work.visit();
        require_tangent_clear(t);
      }
    }
  }
  result.spline_visits = options.max_spline_visits-work.visits;
  result.spline_coefficient_updates = options.max_spline_coefficient_updates-work.coefficients;
  result.junction_visits = options.max_junction_visits-work.predicates;
  return result;
}

bool ruled_plane_trim_matches(const RuledPlaneSection &section,
                               const FaceTrim &trim,
                               double tolerance,
                               ClipWork &work)
{
  RationalBSplineCurve data = *section.fitted.spatial.spline;
  for (Vec3 &p : data.poles) {
    work.visit();
    p = trim.projection->project(p);
  }
  const auto fitted = bspline_curve(data);
  if (!fitted) return false;
  const Edge interval{0, 0, {}, section.fitted.interval[0], section.fitted.interval[1]};
  for (double t : section.fitted.interval) {
    const Vec3 point = evaluate(section.projected, t);
    if (!exact_point(section.projected, t, point, work) || !exact_point(*fitted, t, point, work))
      return false;
  }
  for (const TrimBorder &border : trim.borders) {
    work.visit();
    if (border.map.kind != CurveKind::Line) return false;
    std::vector<Crossing> exact_hits, fitted_hits;
    cut_plane_border(border.edge, border.map, section.projected, interval, {2}, tolerance, work,
                     exact_hits, /*allow_rounded=*/true, /*allow_rounded_section=*/true);
    cut_plane_border(border.edge, border.map, *fitted, interval, {2}, tolerance, work,
                     fitted_hits, /*allow_rounded=*/true, /*allow_rounded_section=*/true);
    // Equal closed-trim start points and the same complete series of
    // represented rim crossings preserve the clipped parameter intervals.
    if (!std::equal(exact_hits.begin(), exact_hits.end(), fitted_hits.begin(), fitted_hits.end(),
                    [](const Crossing &a, const Crossing &b) {
      return a.parameter == b.parameter && a.tangent == b.tangent &&
             a.attachment.parameter == b.attachment.parameter &&
             a.attachment.rounded_line_point == b.attachment.rounded_line_point;
    })) return false;
  }
  return true;
}

bool ruled_section_meets_border(const RuledPlaneSection &section,
                                const Surface &plane,
                                const TrimBorder &border,
                                double offset,
                                double t,
                                ClipWork &work)
{
  // The whole strip crosses this chart edge between its endpoints.
  // The saved spatial edge must independently have one transverse
  // crossing, at the same parameter and exact point as the fitted cut.
  const Vec3 point = evaluate(section.fitted.spatial, offset);
  if (!exact_point(section.fitted.spatial, offset, point, work) ||
      !exact_point(border.spatial, t, point, work))
  {
    return false;
  }
  if (border.spatial.kind == CurveKind::Line) {
    const auto root = detail::isolate_line_plane_root(
        plane, border.spatial, [&]() { work.visit(); });
    return root && root->lower == t && root->upper == t;
  }
  if (border.spatial.kind != CurveKind::BSpline || !work.visits || !work.coefficients) {
    return false;
  }
  const auto roots = intersect_spline_plane(
      border.spatial, border.edge, plane, {0, work.visits, work.coefficients});
  work.visits -= roots.visited;
  work.coefficients -= roots.coefficient_updates;
  return roots.status == SplinePlaneStatus::Complete && roots.roots.size() == 1 &&
         !roots.roots.front().tangent && roots.roots.front().lower == t &&
         roots.roots.front().upper == t;
}

struct RuledTrimLocation {
  double along, across;
};

/** The stored edge can have its own rounded chart parameter after an
 * earlier cut. Isolate that parameter on the entire edge, then require
 * its represented point to agree with the new section's endpoint within
 * its checked spatial rounding bounds. */
bool collect_ruled_border_crossing(const RuledPlaneSection &section,
                                   const Surface &plane,
                                   const TrimBorder &border,
                                   int fixed,
                                   std::optional<RuledTrimLocation> ruling,
                                   const RationalBSplineSurface &spline,
                                   double tolerance,
                                   ClipWork &work,
                                   std::vector<Crossing> &hits)
{
  if (border.spatial.kind != CurveKind::BSpline || !work.visits || !work.coefficients)
    return false;
  const auto roots = detail::intersect_spline_plane_with_work(
      border.spatial, border.edge, plane, {tolerance, work.visits, work.coefficients, true},
      &work.predicates);
  work.visits -= roots.visited;
  work.coefficients -= roots.coefficient_updates;
  if (roots.status != SplinePlaneStatus::Complete || roots.roots.size() != 1) return false;
  const auto &root = roots.roots.front();
  const auto [start, end] = std::minmax(border.edge.start, border.edge.end);
  const double t = root.parameter;
  if (root.tangent || !(start < root.lower && root.upper < end))
    return false;
  const Vec3 uv = evaluate(border.map, t);
  const int along = 1 - fixed;
  const double cut_parameter = ruling ? ruling->along : uv[along];
  if (ruling) {
    if (std::max((long double)ruling->across - root.lower,
                 (long double)root.upper - ruling->across) > uv_tolerance / 16 ||
        uv[fixed] != t || uv[along] != cut_parameter || !exact_point(border.map, t, uv, work))
      return false;
  }
  else {
    const Vec3 a = evaluate(border.map, start), b = evaluate(border.map, end);
    const Vec3 expected = evaluate(section.fitted.parameter_curves[0], cut_parameter);
    if (chart_coordinate_side(border.map, t, along, cut_parameter, work) != 0 ||
        length(uv - expected) > uv_tolerance / 16 ||
        !exact_point(border.map, start, a, work) || !exact_point(border.map, end, b, work) ||
        !detail::spline_plane_crosses_chart_segment(spline, a, b, plane, work.predicates) ||
        !curve_interval_near_vertex(border.map, root.lower, root.upper, uv, uv_tolerance, work))
      return false;
  }
  if (!(section.fitted.interval[0] <= cut_parameter && cut_parameter <= section.fitted.interval[1]))
    return false;
  std::optional<Vec3> point;
  EdgeIntersectionParameter attachment{border.edge.id, t};
  if (root.lower == root.upper) {
    // An exact edge parameter can still give a point whose coordinates
    // need rounding. Round the original homogeneous point once.
    const auto h = exact_spline_position(*border.spatial.spline, t, work);
    Vec3 p;
    for (int axis = 0; axis < 3; ++axis) {
      work.visit();
      const auto coordinate = detail::exact::rounded_ratio(h[axis], h[3]);
      if (!coordinate) return false;
      p[axis] = *coordinate;
    }
    point = p;
  }
  else {
    point = detail::represented_spline_plane_root(border.spatial, plane, root, tolerance);
    attachment.rounded_spline_root = RoundedSplinePlaneRoot{plane.id, root.lower, root.upper};
  }
  const Vec3 fitted = evaluate(section.fitted.spatial, cut_parameter);
  if (!point || !within_vertex_rounding(fitted, *point, work) ||
      !curve_interval_near_vertex(section.fitted.spatial, cut_parameter, cut_parameter,
                                  *point, tolerance, work) ||
      !curve_interval_near_vertex(border.spatial, root.lower, root.upper, *point, tolerance, work))
    return false;
  const bool changed = !ruling || t != ruling->across || fitted != *point ||
                       !exact_point(section.fitted.parameter_curves[0], cut_parameter, uv, work);
  const auto join = changed ?
      std::optional(SectionJoin{*point, uv, ruling ? Id(0) : border.edge.id}) : std::nullopt;
  hits.push_back({cut_parameter, attachment, false, join});
  return true;
}

bool stable_diagonal_strip_borders(const FaceTrim &trim,
                                   const RuledPlaneSection &section,
                                   int fixed,
                                   ClipWork &work,
                                   const auto &prove_crossing)
{
  const int along = 1 - fixed;
  const Curve &map = section.fitted.parameter_curves[0];
  for (const TrimBorder &border : trim.borders) {
    if (border.map.kind != CurveKind::Line && !straight_spline(border.map)) return false;
    const auto side = [&](double t) {
      work.visit();
      Expansion distance;
      Expansion weight{1};
      if (border.map.kind == CurveKind::Line) {
        auto exact = detail::exact::product_sum(
            {{border.map.origin[fixed]}, {border.map.u[fixed], t}, {-map.origin[fixed]},
             {-map.u[fixed], border.map.origin[along]}, {-map.u[fixed], border.map.u[along], t}});
        if (!exact) return 0;
        distance = std::move(*exact);
      }
      else {
        auto point = exact_spline_position(*border.map.spline, t, work);
        distance = std::move(point[fixed]);
        weight = std::move(point[3]);
        if (!detail::exact::accumulate_scaled(distance, weight, -map.origin[fixed]) ||
            !detail::exact::accumulate_scaled(distance, point[along], -map.u[fixed]))
          return 0;
      }
      auto lower = distance;
      // Both endpoints must clear the entire band. Because the border
      // map is affine, equal signs exclude a crossing everywhere on it.
      if (!detail::exact::accumulate_scaled(lower, weight, -section.strip_radius) ||
          !detail::exact::accumulate_scaled(distance, weight, section.strip_radius))
        return 0;
      if (lower.back() > 0) return 1;
      if (distance.back() < 0) return -1;
      return 0;
    };
    const int a = side(border.edge.start), b = side(border.edge.end);
    if (!a || !b) return false;
    if (a == b) continue;
    if (border.map.kind != CurveKind::Line || border.map.u[along] != 0 ||
        border.map.origin[fixed] != 0 || border.map.u[fixed] != 1)
    {
      if (!prove_crossing(border, std::nullopt)) return false;
      continue;
    }
    // This border follows one ruling, so the proven band contains its
    // unique crossing. Its stored spatial edge must agree with the fit.
    const double offset = border.map.origin[along];
    const double t = std::fma(map.u[fixed], offset, map.origin[fixed]);
    // The nominal chart value may itself round. The saved-edge path
    // treats it as a candidate and isolates the spatial root separately.
    if (!std::isfinite(t) || !prove_crossing(border, RuledTrimLocation{offset, t}))
      return false;
  }
  return true;
}

bool diagonal_section_inside_plane(const RuledPlaneSection &section,
                                   const SurfaceBounds &chart_bounds,
                                   const FaceTrim &plane_trim,
                                   int along,
                                   double tolerance,
                                   ClipWork &work)
{
  // The planar rim cannot affect the cut if both projected curves stay
  // inside it wherever the spline face could retain a section.
  auto [start, end] = section.fitted.interval;
  start = std::max(start, chart_bounds.min[along]);
  end = std::min(end, chart_bounds.max[along]);
  if (start > end) return true;
  const auto inside = [&](auto &&self, double a, double b, int depth) -> bool {
    const auto original = bound_trim_curve(section.projected, a, b, work);
    const auto fitted = bound_trim_curve(section.fitted.spatial, a, b, work);
    if (!original || !fitted) return false;
    if (projected_trim_contains_bounds(plane_trim, *original, {2}, tolerance, work) &&
        planar_trim_contains_bounds(plane_trim, *fitted, tolerance, work))
      return true;
    const double middle = std::midpoint(a, b);
    return depth > 0 && work.predicates && a < middle && middle < b &&
           self(self, a, middle, depth - 1) && self(self, middle, b, depth - 1);
  };
  return inside(inside, start, end, 12);
}

/** The other planar face of this native rim must contain the ruling
 * direction. Then intersecting it fixes the same spline parameter as
 * crossing the projected rim. */
const Surface *rim_neighbor_plane(const Model &source,
                                  const Face &face,
                                  const TrimBorder &rim,
                                  PlaneProjection projection,
                                  ClipWork &work)
{
  const Surface *neighbor = nullptr;
  for (const Face &candidate : source.faces) {
    if (candidate.id == face.id) continue;
    work.visit();
    const auto contains = [&](const auto &loop) {
      return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
        work.visit();
        return use.edge == rim.edge.id;
      });
    };
    if (!contains(candidate.outer) &&
        std::none_of(candidate.holes.begin(), candidate.holes.end(), contains))
      continue;
    if (neighbor) return nullptr;
    neighbor = surface(source, candidate.surface);
    if (!neighbor || neighbor->kind != SurfaceKind::Plane) return nullptr;
  }
  if (!neighbor) return nullptr;
  const int x = projection.axis(0), y = projection.axis(1);
  if (product_sum_sign({{neighbor->u[x], neighbor->v[y]},
                        {-neighbor->u[y], neighbor->v[x]}}) != 0 ||
      detail::exact::line_plane_sign(*neighbor, rim.spatial, rim.edge.start) != 0 ||
      detail::exact::line_plane_sign(*neighbor, rim.spatial, rim.edge.end) != 0)
    return nullptr;
  return neighbor;
}

std::optional<std::vector<Crossing>> diagonal_section_rim_hits(
    const Model &source,
    const Face &plane_face,
    const RationalBSplineSurface &spline,
    const RuledPlaneSection &section,
    const SurfaceBounds &chart_bounds,
    const FaceTrim &plane_trim,
    int along,
    double tolerance,
    size_t max_hits,
    ClipWork &work)
{
  const auto projection = *plane_trim.projection;
  RationalBSplineCurve projected_fit = *section.fitted.spatial.spline;
  for (Vec3 &p : projected_fit.poles) {
    work.visit();
    p = projection.project(p);
  }
  const auto fit = bspline_curve(std::move(projected_fit));
  if (!fit) return {};
  for (const double t : section.fitted.interval) {
    const Vec3 p = evaluate(section.projected, t);
    if (!exact_point(section.projected, t, p, work) || !exact_point(*fit, t, p, work))
      return {};
  }
  const auto [start, end] = section.fitted.interval;
  const Edge interval{0, 0, {}, start, end};
  const Curve &map = section.fitted.parameter_curves[0];
  std::vector<Crossing> hits;
  for (const TrimBorder &border : plane_trim.borders) {
    work.visit();
    if (border.map.kind != CurveKind::Line || border.spatial.kind != CurveKind::Line)
      return {};
    const Surface fence = uv_line_plane(border.map);
    const auto search = [&](const Curve &curve) {
      require(work.visits && work.coefficients, "Diagonal rim root budget exhausted");
      auto roots = detail::intersect_spline_plane_with_work(
          curve, interval, fence, {tolerance, work.visits, work.coefficients, true},
          &work.predicates);
      work.visits -= roots.visited;
      work.coefficients -= roots.coefficient_updates;
      return roots;
    };
    const auto original = search(section.projected), fitted = search(*fit);
    if (original.status != SplinePlaneStatus::Complete ||
        fitted.status != SplinePlaneStatus::Complete ||
        original.intersection.state == EdgePlaneState::Coincident ||
        fitted.intersection.state == EdgePlaneState::Coincident ||
        original.roots.size() != fitted.roots.size())
      return {};
    const Surface *neighbor = nullptr;
    const int axis = std::abs(border.map.u.x) >= std::abs(border.map.u.y) ? 0 : 1;
    const bool increasing = border.map.u[axis] > 0;
    const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
    const double first = increasing ? low : high, last = increasing ? high : low;
    const auto compare = [&](double position, double parameter) {
      work.visit();
      return product_sum_sign({{position}, {-border.map.origin[axis]},
                               {-border.map.u[axis], parameter}});
    };
    for (size_t i = 0; i < original.roots.size(); ++i) {
      const auto &root = original.roots[i], &other = fitted.roots[i];
      if (root.parameter != other.parameter || root.lower != other.lower ||
          root.upper != other.upper || root.tangent || other.tangent)
        return {};
      const auto before = bound_trim_curve(section.projected, root.lower, root.upper, work);
      const auto after = bound_trim_curve(*fit, root.lower, root.upper, work);
      if (!before || !after) return {};
      const double lo = std::min(before->min[axis], after->min[axis]);
      const double hi = std::max(before->max[axis], after->max[axis]);
      if (compare(hi, first) == -1 || compare(lo, last) == 1) continue;
      if (compare(lo, first) != 1 || compare(hi, last) != -1)
        return {};
      // Retain the same finite rim crossings on both projections even
      // outside the spline trim, where no event will be needed.
      const auto uv = bound_trim_curve(map, root.lower, root.upper, work);
      if (!uv) return {};
      if (disjoint_bounds(*uv, chart_bounds, uv_tolerance)) continue;
      if (!(start < root.lower && root.upper < end) || hits.size() == max_hits)
        return {};

      const double t = root.parameter;
      const auto point = root.lower == root.upper ?
          std::optional(evaluate(section.projected, t)) :
          detail::represented_spline_plane_root(section.projected, fence, root, tolerance);
      if (!point) return {};
      const auto rim_t = detail::exact_straight_edge_parameter(
          border.map, border.edge, *point, [&]() { work.visit(); });
      if (!rim_t || !(low < *rim_t && *rim_t < high)) return {};
      // The exact rim parameter fixes the spatial point even if a world
      // coordinate of the line itself needs rounding.
      Vec3 spatial;
      for (int j = 0; j < 3; ++j) {
        spatial[j] = std::fma(border.spatial.u[j], *rim_t, border.spatial.origin[j]);
      }
      if (projection.project(spatial) != *point) return {};
      const auto extent = bound_trim_curve(section.fitted.spatial, root.lower, root.upper, work);
      if (!extent) return {};
      for (int j = 0; j < 3; ++j) {
        if (std::max((long double)spatial[j] - extent->min[j],
                     (long double)extent->max[j] - spatial[j]) > (long double)tolerance / 16)
          return {};
      }

      if (!neighbor) neighbor = rim_neighbor_plane(source, plane_face, border, projection, work);
      if (!neighbor) return {};
      work.visit(spline.poles.size());
      auto isoline = spline_isocurve(spline, along, t);
      if (!isoline) return {};
      // Use the same plane incidence rule as the neighboring section.
      // Its projection must reduce to this one rim point over the whole
      // ruling, making the native split key independent of face order.
      for (Vec3 &pole : isoline->poles) {
        const auto on_plane = detail::exact_plane_point(
            pole, *neighbor, tolerance / 16, [&]() { work.visit(); });
        if (!on_plane || projection.project(*on_plane) != *point) return {};
        pole = *on_plane;
      }
      const auto cap = bspline_curve(std::move(*isoline));
      if (!cap || !work.visits || !work.coefficients) return {};
      const auto &knots = cap->spline->knots;
      const Edge cap_interval{0, 0, {}, knots[cap->spline->degree], knots[cap->spline->poles.size()]};
      const auto joining = detail::intersect_spline_plane_with_work(
          *cap, cap_interval, *surface(source, plane_face.surface),
          {0, work.visits, work.coefficients}, &work.predicates);
      work.visits -= joining.visited;
      work.coefficients -= joining.coefficient_updates;
      if (joining.status != SplinePlaneStatus::Complete || joining.roots.size() != 1)
        return {};
      const auto &join = joining.roots.front();
      if (join.tangent || join.lower != join.upper ||
          !(cap_interval.start < join.parameter && join.parameter < cap_interval.end) ||
          evaluate(*cap, join.parameter) != spatial)
        return {};
      Vec3 chart_join;
      chart_join[along] = t;
      chart_join[1 - along] = join.parameter;
      hits.push_back({t, {border.edge.id, *rim_t}, false, SectionJoin{spatial, chart_join}});
    }
  }
  return hits;
}

/** A degree-one knot interval is exactly the blend of its two active rows.
 * Keep the native knot values and require the entire trimmed face to clear
 * any internal seam before restricting the intersection proof to those rows. */
std::optional<RationalBSplineSurface> active_ruled_span(const RationalBSplineSurface &s,
                                                       SurfaceDomain &chart,
                                                       const SurfaceBounds &trim,
                                                       int fixed,
                                                       ClipWork &work)
{
  const auto &knots = fixed == 0 ? s.u_knots : s.v_knots;
  const auto end = knots.begin() + (fixed == 0 ? s.u_count : s.v_count);
  const auto upper = std::upper_bound(knots.begin() + 1, end, trim.min[fixed]);
  const size_t span = std::max<size_t>(1, upper - knots.begin() - 1);
  const double low = knots[span], high = knots[span + 1];
  if (!(low < high) || low < chart.min[fixed] || high > chart.max[fixed] ||
      (low > chart.min[fixed] && trim.min[fixed] <= low) ||
      (high < chart.max[fixed] && trim.max[fixed] >= high))
  {
    return {};
  }

  RationalBSplineSurface patch;
  patch.u_degree = s.u_degree;
  patch.v_degree = s.v_degree;
  patch.u_count = fixed == 0 ? 2 : s.u_count;
  patch.v_count = fixed == 1 ? 2 : s.v_count;
  work.visit(patch.u_count * patch.v_count + (fixed == 0 ? s.v_knots.size() : s.u_knots.size()));
  patch.u_knots = fixed == 0 ? std::vector<double>{low, low, high, high} : s.u_knots;
  patch.v_knots = fixed == 1 ? std::vector<double>{low, low, high, high} : s.v_knots;
  for (size_t v = 0; v < patch.v_count; ++v) {
    for (size_t u = 0; u < patch.u_count; ++u) {
      const size_t index = (v + (fixed == 1 ? span - 1 : 0)) * s.u_count +
                           u + (fixed == 0 ? span - 1 : 0);
      patch.poles.push_back(s.poles[index]);
      patch.weights.push_back(s.weights[index]);
    }
  }
  chart.min[fixed] = low;
  chart.max[fixed] = high;
  return patch;
}

struct TranslatedRulingSection {
  Curve spatial, map;
  std::vector<detail::ExactHomogeneousPoint> world_controls, chart_controls;
  int along;
  double chart_error = 0;
};

std::optional<Vec3> rounded_homogeneous_point(const detail::ExactHomogeneousPoint &point,
                                              ClipWork &work)
{
  Vec3 result;
  for (int axis = 0; axis < 3; ++axis) {
    work.visit();
    const auto value = detail::exact::rounded_ratio(point[axis], point[3]);
    if (!value) return {};
    result[axis] = *value;
  }
  return result;
}

/** Choose a nearby represented control with exact incidence on the original
 * plane. The whole generated curve is verified against its native maps later. */
std::optional<Vec3> represented_plane_control(Vec3 point,
                                               const Surface &plane,
                                               double tolerance,
                                               ClipWork &work)
{
  const auto visit = [&]() { work.visit(); };
  if (const auto exact = detail::exact_plane_point(point, plane, tolerance, visit)) {
    return exact;
  }
  const Vec3 normal = cross(plane.u, plane.v), delta = point - plane.origin;
  const double norm = dot(normal, normal);
  if (!(norm > 0) || !std::isfinite(norm)) return {};
  const double u = dot(cross(delta, plane.v), normal) / norm;
  const double v = dot(cross(plane.u, delta), normal) / norm;
  const double magnitude = std::max(std::abs(u), std::abs(v));
  if (!(magnitude > 0) || !std::isfinite(magnitude)) return {};
  const int exponent = std::ilogb(magnitude);
  for (int bits = 52; bits >= 32; --bits) {
    const int shift = bits - exponent;
    const double a = std::ldexp(std::round(std::ldexp(u, shift)), -shift);
    const double b = std::ldexp(std::round(std::ldexp(v, shift)), -shift);
    const Vec3 candidate = plane.origin + plane.u * a + plane.v * b;
    Curve sample;
    sample.origin = candidate;
    work.visit();
    if (length(candidate - point) <= tolerance &&
        detail::exact::line_plane_sign(plane, sample, 0) == 0)
    {
      return candidate;
    }
  }
  return {};
}

/** Eliminate the affine ruling coordinate in homogeneous arithmetic. For
 * translated rows with equal weights, the plane equation is linear in that
 * coordinate and the section has the same positive weight function. */
std::optional<TranslatedRulingSection> translated_ruling_section(
    const RationalBSplineSurface &spline,
    const SurfaceDomain &chart,
    const Surface &plane,
    int fixed,
    double tolerance,
    ClipWork &work,
    bool allow_degree_elevation = false,
    bool allow_rounded_plane = false)
{
  using namespace detail::exact;
  const int along = 1 - fixed;
  const std::array degrees{spline.u_degree, spline.v_degree};
  const std::array counts{spline.u_count, spline.v_count};
  const std::array knots{&spline.u_knots, &spline.v_knots};
  const int degree = degrees[along];
  if (degrees[fixed] != 1 || counts[fixed] != 2 || degree < 2 ||
      degree > detail::max_exact_spline_degree || counts[along] != size_t(degree + 1))
  {
    return {};
  }
  for (int axis = 0; axis < 2; ++axis) {
    if (knots[axis]->front() != chart.min[axis] || knots[axis]->back() != chart.max[axis] ||
        (*knots[axis])[degrees[axis]] != chart.min[axis] ||
        (*knots[axis])[counts[axis]] != chart.max[axis])
    {
      return {};
    }
  }
  const auto visit = [&]() { work.visit(); };
  const auto index = [&](int i, int row) {
    return fixed == 0 ? i * spline.u_count + row : row * spline.u_count + i;
  };
  const Vec3 direction = spline.poles[index(0, 1)] - spline.poles[index(0, 0)];
  const auto height = detail::exact_plane_height(plane, visit);
  const detail::ExactHomogeneousPoint vector{{{direction.x}, {direction.y}, {direction.z}, {0}}};
  auto slope = height(vector);
  if (!slope.back()) return {};
  const int sign = slope.back() > 0 ? 1 : -1;
  for (long double &value : slope) value *= sign;
  const double first_weight = spline.weights[index(0, 0)];
  const double last_weight = spline.weights[index(degree, 0)];
  bool affine_weights = true;
  for (int i = 1; i < degree; ++i) {
    work.visit();
    affine_weights &= product_sum_sign({{double(degree), spline.weights[index(i, 0)]},
                                        {double(i - degree), first_weight},
                                        {-double(i), last_weight}}) == 0;
  }
  if (!affine_weights && (!allow_degree_elevation || degree == detail::max_exact_spline_degree)) {
    return {};
  }
  const double a = chart.min[along], b = chart.max[along];
  const double c = chart.min[fixed], d = chart.max[fixed];
  RationalBSplineCurve spatial{degree, *knots[along], {}, {}};
  RationalBSplineCurve map = spatial;
  TranslatedRulingSection result;
  result.along = along;
  for (int i = 0; i <= degree; ++i) {
    const size_t low = index(i, 0), high = index(i, 1);
    const double weight = spline.weights[low];
    work.visit();
    if (weight != spline.weights[high]) {
      return {};
    }
    for (int axis = 0; axis < 3; ++axis) {
      work.visit();
      if (product_sum_sign({{spline.poles[high][axis]}, {-spline.poles[low][axis]},
                            {-direction[axis]}}) != 0)
      {
        return {};
      }
    }
    const auto base = detail::exact_spline_control(spline.poles[low], weight, visit);
    const auto h = height(base);
    detail::ExactHomogeneousPoint world, uv;
    for (int coord = 0; coord < 4; ++coord) {
      accumulate_product(world[coord], base[coord], slope, 1, work);
      if (coord < 3) {
        work.visit();
        if (!accumulate_scaled(world[coord], h, -sign * direction[coord])) return {};
      }
    }

    uv[2] = {0};
    uv[3] = world[3];
    if (!accumulate_scaled(uv[fixed], world[3], c) ||
        !accumulate_scaled(uv[fixed], h, -sign * d) ||
        !accumulate_scaled(uv[fixed], h, sign * c))
    {
      return {};
    }
    if (!affine_weights) {
      // The spatial projection keeps its original degree. Only the UV product U*W
      // needs degree elevation when the weight function is non-affine.
      const auto point = rounded_homogeneous_point(world, work);
      const auto on_plane = point ? represented_plane_control(*point, plane, tolerance / 64, work) :
                                    std::nullopt;
      if (!on_plane && !(allow_rounded_plane && point)) return {};
      spatial.poles.push_back(on_plane ? *on_plane : *point);
      spatial.weights.push_back(weight);
      result.world_controls.push_back(std::move(world));
      result.chart_controls.push_back(std::move(uv));
      continue;
    }
    // Bernstein coefficients of u*W(u), with the common denominator
    // cleared. An affine W keeps this product within a quadratic basis.
    const int order = degree * (degree - 1);
    const int first = i * (degree - 1) - i * (i - 1), last = i * (i - 1);
    work.visit();
    const auto coordinate = product_sum({{double(order), a, weight},
                                         {double(first), b, first_weight},
                                         {-double(first), a, first_weight},
                                         {double(last), b, last_weight},
                                         {-double(last), a, last_weight}});
    const auto denominator = product_sum({{double(order), weight}});
    const auto u = coordinate && denominator ? rounded_ratio(*coordinate, *denominator) :
                                               std::nullopt;
    if (!u) return {};
    auto residual = *coordinate;
    if (!accumulate_scaled(residual, *denominator, -*u) || residual.back() != 0) return {};
    if (!accumulate_scaled(uv[along], world[3], *u)) return {};
    const auto p = rounded_homogeneous_point(world, work);
    const auto q = rounded_homogeneous_point(uv, work);
    const auto on_plane = p ? represented_plane_control(*p, plane, tolerance / 64, work) :
                              std::nullopt;
    if ((!on_plane && !(allow_rounded_plane && p)) || !q) return {};
    spatial.poles.push_back(on_plane ? *on_plane : *p);
    spatial.weights.push_back(weight);
    map.poles.push_back(*q);
    map.weights.push_back(weight);
    result.world_controls.push_back(std::move(world));
    result.chart_controls.push_back(std::move(uv));
  }
  if (!affine_weights) {
    // Elevation combines adjacent controls with weights order-i and i. The same
    // weights multiply the two endpoints of the native parameter for U*W.
    const auto &prior_world = result.world_controls;
    const auto prior_uv = std::move(result.chart_controls);
    result.chart_controls.clear();
    const int order = degree + 1;
    map.degree = order;
    map.knots.assign(order + 1, a);
    map.knots.insert(map.knots.end(), order + 1, b);
    for (int i = 0; i <= order; ++i) {
      detail::ExactHomogeneousPoint chart_point;
      for (auto &component : chart_point) component = {0};
      const auto append = [&](int j, int coefficient, double u) {
        if (!coefficient) return true;
        work.visit(3);
        const auto scaled = product_sum({{double(coefficient), u}});
        const auto &weight = prior_world[j][3];
        if (!scaled || !accumulate_scaled(chart_point[3], weight, coefficient) ||
            !accumulate_scaled(chart_point[fixed], prior_uv[j][fixed], coefficient))
        {
          return false;
        }
        accumulate_product(chart_point[along], weight, *scaled, 1, work);
        return true;
      };
      if (!append(i, order - i, a) || !append(i - 1, i, b)) return {};
      const auto weight = rounded_ratio(chart_point[3], slope);
      const auto q = rounded_homogeneous_point(chart_point, work);
      if (!q || !weight || *weight <= 0) return {};
      map.poles.push_back(*q);
      map.weights.push_back(*weight);
      result.chart_controls.push_back(std::move(chart_point));
    }
  }
  const auto spatial_curve = bspline_curve(std::move(spatial));
  const auto map_curve = bspline_curve(std::move(map));
  if (!spatial_curve || !map_curve) return {};
  result.spatial = *spatial_curve;
  result.map = *map_curve;
  return result;
}

std::vector<detail::ExactHomogeneousPoint> restrict_section_controls(
    const RationalBSplineCurve &basis,
    std::span<const detail::ExactHomogeneousPoint> controls,
    double low,
    double high,
    ClipWork &work)
{
  const int degree = basis.degree;
  const auto visit = [&]() { work.visit(); };
  std::vector<detail::ExactHomogeneousPoint> result;
  for (int i = 0; i <= (low == high ? 0 : degree); ++i) {
    std::array<double, detail::max_exact_spline_degree> arguments;
    std::fill_n(arguments.begin(), degree - i, low);
    std::fill_n(arguments.begin() + degree - i, i, high);
    result.push_back(detail::exact_homogeneous_blossom(
        basis.knots, degree, std::span(arguments).first(degree),
        [&](size_t index) { return controls[index]; }, visit));
  }
  return result;
}

std::optional<Curve> refit_planar_section_span(const Curve &section,
                                               const Edge &trim,
                                               const Surface &plane,
                                               Vec3 first,
                                               Vec3 last,
                                               double tolerance,
                                               ClipWork &work,
                                               bool allow_rounded_controls)
{
  if (!section.spline ||
      (!allow_rounded_controls && !uniform_weights(*section.spline)) ||
      section.spline->degree > detail::max_exact_spline_degree)
  {
    return {};
  }
  const RationalBSplineCurve &basis = *section.spline;
  const double start = trim.start, end = trim.end;
  const auto next = std::upper_bound(basis.knots.begin(), basis.knots.end(), start);
  if (next == basis.knots.begin() || next == basis.knots.end() || *next < end ||
      !(start < end))
  {
    return {};
  }
  const size_t span = size_t(next - basis.knots.begin() - 1);
  RationalBSplineCurve fitted;
  fitted.degree = basis.degree;
  fitted.knots.insert(fitted.knots.end(), basis.degree + 1, start);
  fitted.knots.insert(fitted.knots.end(), basis.degree + 1, end);
  const bool rational = !uniform_weights(basis);
  for (int i = 0; i <= basis.degree; ++i) {
    const bool endpoint = i == 0 || i == basis.degree;
    if (endpoint && !rational) {
      fitted.poles.push_back(i == 0 ? first : last);
      fitted.weights.push_back(1);
      continue;
    }
    std::array<double, detail::max_exact_spline_degree> arguments;
    std::fill_n(arguments.begin(), basis.degree - i, start);
    std::fill_n(arguments.begin() + basis.degree - i, i, end);
    Expansion denominator;
    const auto control = detail::exact_spline_blossom(
        basis, span, std::span(arguments).first(basis.degree), [&]() { work.visit(); },
        rational ? &denominator : nullptr);
    const auto weight = rational ? detail::exact::rounded_ratio(control[3], denominator) :
                                   std::optional(1.0);
    if (!weight || *weight <= 0) {
      return {};
    }
    fitted.weights.push_back(*weight);
    if (endpoint) {
      fitted.poles.push_back(i == 0 ? first : last);
      continue;
    }
    const auto point = rounded_homogeneous_point(control, work);
    const auto planar = point ? represented_plane_control(*point, plane, tolerance / 64, work) :
                                std::nullopt;
    if (!planar && !(allow_rounded_controls && point)) {
      return {};
    }
    // The exact restriction can need a rounded control at an oblique plane.
    // This mode requires the caller to verify the whole curve against its face maps.
    fitted.poles.push_back(planar ? *planar : *point);
  }
  return bspline_curve(std::move(fitted));
}

/** Tighten a simple root's Bernstein enclosure with exact half steps until
 * every Cartesian coordinate has one canonical rounded value. */
std::optional<Vec3> canonical_section_contact(
    std::vector<detail::ExactHomogeneousPoint> controls,
    const auto &height,
    ClipWork &work)
{
  const long double first = height(controls.front()).back();
  const long double last = height(controls.back()).back();
  if (controls.size() == 1) {
    return first == 0 ? rounded_homogeneous_point(controls.front(), work) : std::nullopt;
  }
  if (!first || !last || (first > 0) == (last > 0)) {
    return {};
  }
  const int side = first > 0 ? 1 : -1;
  for (int iteration = 0; iteration < 32; ++iteration) {
    const auto point = rounded_homogeneous_point(controls.front(), work);
    if (point && std::all_of(controls.begin() + 1, controls.end(), [&](const auto &control) {
          return rounded_homogeneous_point(control, work) == point;
        }))
    {
      return point;
    }
    auto level = controls;
    std::vector<detail::ExactHomogeneousPoint> lower{level.front()}, upper{level.back()};
    while (level.size() > 1) {
      for (size_t i = 0; i + 1 < level.size(); ++i) {
        for (int axis = 0; axis < 4; ++axis) {
          work.visit();
          Expansion value{0};
          if (!detail::exact::accumulate_scaled(value, level[i][axis], .5L) ||
              !detail::exact::accumulate_scaled(value, level[i + 1][axis], .5L))
          {
            return {};
          }
          level[i][axis] = std::move(value);
        }
      }
      level.pop_back();
      lower.push_back(level.front());
      upper.push_back(level.back());
    }
    const long double middle = height(level.front()).back();
    if (!middle) return rounded_homogeneous_point(level.front(), work);
    if ((middle > 0 ? 1 : -1) == side) {
      std::reverse(upper.begin(), upper.end());
      controls = std::move(upper);
    }
    else {
      controls = std::move(lower);
    }
  }
  return {};
}

std::optional<SplinePlaneIntersection> translated_section_border_roots(
    const RationalBSplineCurve &basis,
    std::span<const detail::ExactHomogeneousPoint> controls,
    const auto &height,
    ClipWork &work)
{
  using namespace detail::exact;
  RationalBSplineCurve scalar{basis.degree, basis.knots, {}, {}};
  scalar.weights.assign(controls.size(), 1);
  double magnitude = 0;
  for (size_t i = 0; i < controls.size(); ++i) {
    auto exact = height(controls[i]);
    work.visit();
    const auto value = rounded_ratio(exact, {1});
    if (!value || !accumulate_scaled(exact, {1}, -*value) || exact.back() != 0) return {};
    scalar.poles.push_back({double(i), 0, *value});
    magnitude = std::max(magnitude, std::abs(*value));
  }
  const auto original = bspline_curve(std::move(scalar));
  if (!original || !work.visits || !work.coefficients) return {};
  Surface zero;
  zero.u = {1, 0, 0};
  zero.v = {0, 1, 0};
  // The scalar curve stores the exact numerator. Its units are arbitrary;
  // the represented contact and its native geometric tolerance are checked
  // independently, after the complete root isolation.
  const double residual = std::max(std::numeric_limits<double>::min(),
                                  magnitude * 128 * std::numeric_limits<double>::epsilon());
  auto roots = detail::intersect_spline_plane_with_work(
      *original, Edge{0, 0, {}, basis.knots.front(), basis.knots.back()}, zero,
      {residual, work.visits, work.coefficients, true}, &work.predicates);
  work.visits -= roots.visited;
  work.coefficients -= roots.coefficient_updates;
  if (roots.status != SplinePlaneStatus::Complete ||
      roots.intersection.state == EdgePlaneState::Coincident)
  {
    return {};
  }
  return roots;
}

std::optional<detail::SplinePlaneFaceCuts> collect_translated_ruling_cuts(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    const BoundaryPlaneOptions &options,
    const SplinePlaneSectionCurves &previous,
    size_t max_verification_visits,
    size_t max_cuts)
{
  using namespace detail::exact;
  if (previous.discovery.visited >= options.max_spline_visits ||
      previous.discovery.coefficient_updates >= options.max_spline_coefficient_updates ||
      previous.verification_visits >= max_verification_visits)
  {
    return {};
  }
  ClipWork work{options.max_spline_visits - previous.discovery.visited,
                options.max_spline_coefficient_updates - previous.discovery.coefficient_updates,
                options.max_junction_visits, true};
  const double tolerance = options.tolerance.distance;
  auto section = translated_ruling_section(*support.spline, chart, plane, 0, tolerance, work);
  if (!section) section = translated_ruling_section(*support.spline, chart, plane, 1, tolerance, work);
  if (!section) return {};
  const int along = section->along, fixed = 1 - along;
  const auto &basis = *section->spatial.spline;
  const auto visit = [&]() { work.visit(); };
  size_t trim_edges = options.max_edges;
  const auto roof = prepare_trim(source, spline_face, support, &chart, trim_edges, tolerance, work);
  const auto rim = prepare_trim(source, plane_face, plane, nullptr, trim_edges, tolerance, work);
  struct Contact {
    SplinePlaneRoot root;
    Vec3 position;
    EdgeIntersectionParameter attachment;
  };
  std::vector<Contact> contacts;
  for (const TrimBorder &border : rim.borders) {
    const auto &line = border.spatial;
    const auto &edge = border.edge;
    work.visit(2);
    if (line.kind != CurveKind::Line || detail::exact::line_plane_sign(plane, line, edge.start) != 0 ||
        detail::exact::line_plane_sign(plane, line, edge.end) != 0)
    {
      return {};
    }
    Surface cutting;
    cutting.origin = line.origin;
    cutting.u = line.u;
    cutting.v[rim.projection->omitted] = 1;
    const auto height = detail::exact_plane_height(cutting, visit);
    const auto roots = translated_section_border_roots(basis, section->world_controls, height, work);
    if (!roots) return {};
    const int p = rim.projection->axis(0), q = rim.projection->axis(1);
    const int axis = std::abs(line.u[p]) >= std::abs(line.u[q]) ? p : q;
    const auto [low, high] = std::minmax(edge.start, edge.end);
    for (const auto &root : roots->roots) {
      auto enclosure = restrict_section_controls(
          basis, section->world_controls, root.lower, root.upper, work);
      const auto compare = [&](double t, int sign) {
        return std::all_of(enclosure.begin(), enclosure.end(), [&](const auto &h) {
          work.visit();
          auto difference = h[axis];
          Expansion slope{0};
          require(accumulate_scaled(slope, h[3], line.u[axis]) &&
                      accumulate_scaled(difference, h[3], -line.origin[axis]) &&
                      accumulate_scaled(difference, slope, -t),
                  "Ruled section rim comparison overflow");
          return difference.back() * sign * (line.u[axis] > 0 ? 1 : -1) > 0;
        });
      };
      if (compare(low, -1) || compare(high, 1)) continue;
      if (root.tangent || !compare(low, 1) || !compare(high, -1) ||
          !(chart.min[along] < root.lower && root.upper < chart.max[along]) ||
          contacts.size() == options.max_events)
      {
        return {};
      }
      const auto point = canonical_section_contact(enclosure, height, work);
      if (!point || !curve_interval_near_vertex(
                        section->spatial, root.lower, root.upper, *point, tolerance, work))
      {
        return {};
      }
      EdgeIntersectionParameter attachment{edge.id, 0};
      if (root.lower == root.upper) {
        const auto contact = detail::interior_line_spline_contact(
            line, edge, enclosure.front(), tolerance, visit);
        if (!contact || contact->position != *point) return {};
        const auto h = restrict_section_controls(
            basis, section->chart_controls, root.parameter, root.parameter, work).front();
        const auto uv = rounded_homogeneous_point(h, work);
        if (!uv || (*uv)[along] != root.parameter) return {};
        auto residual = h[fixed];
        work.visit();
        if (!accumulate_scaled(residual, h[3], -(*uv)[fixed])) return {};
        if (residual.back() != 0) {
          const double coordinate = (*uv)[fixed];
          const double other = std::nextafter(coordinate, residual.back() > 0 ? INFINITY : -INFINITY);
          const auto [a, b] = std::minmax(coordinate, other);
          const auto exact = detail::exact_affine_isoline_point(
              *support.spline, root.parameter, fixed, a, b, coordinate, plane, visit);
          const auto proved = exact ?
              detail::interior_line_spline_contact(line, edge, *exact, tolerance, visit) : std::nullopt;
          if (!proved || !detail::same_line_spline_contact(*contact, *proved)) return {};
          attachment.parameter = contact->parameter;
          attachment.rounded_line_point = true;
          attachment.rounded_line_spline = RoundedLineSplinePoint{
              section->spatial.spline, root.parameter, support.id, *uv,
              RoundedIsolineRoot{a, b, fixed, rim.projection->omitted, plane.id}};
          contacts.push_back({root, *point, std::move(attachment)});
          continue;
        }
      }
      // A non-representable section parameter can still give a canonical
      // Cartesian point exactly on the original Line (for example along a
      // coordinate-aligned rim). Its native split is independent of the cut.
      const auto exact = detail::exact_straight_edge_parameter(line, edge, *point, visit);
      const auto native = exact ? exact : detail::rounded_line_point_parameter(line, edge, *point, tolerance);
      if (!native || !(low < *native && *native < high)) return {};
      attachment.parameter = *native;
      attachment.rounded_line_point = !exact;
      contacts.push_back({root, *point, std::move(attachment)});
    }
  }
  std::sort(contacts.begin(), contacts.end(), [](const Contact &a, const Contact &b) {
    return a.root.parameter < b.root.parameter;
  });
  detail::SplinePlaneFaceCuts result;
  result.verification_visits = previous.verification_visits;
  std::vector<Id> published(contacts.size());
  for (size_t i = 0; i <= contacts.size(); ++i) {
    const double low = i ? contacts[i - 1].root.upper : chart.min[along];
    const double high = i < contacts.size() ? contacts[i].root.lower : chart.max[along];
    const double mid = std::midpoint(low, high);
    if (!(low < mid && mid < high) || !work.predicates) return {};
    const auto h = restrict_section_controls(basis, section->world_controls, mid, mid, work).front();
    const auto point = rounded_homogeneous_point(h, work);
    if (!point) return {};
    const Vec3 projected = rim.projection->project(*point);
    const auto state = rim.classifier.classify({projected.x, projected.y}, tolerance, work.predicates);
    work.predicates -= state.visited;
    if (state.status != UVArrangementStatus::Success) return {};
    if (!state.inside) continue;
    if (i == 0 || i == contacts.size() || result.cuts.size() >= max_cuts) return {};

    const auto &first = contacts[i - 1].root;
    const auto &last = contacts[i].root;
    const auto original = restrict_section_controls(
        basis, section->chart_controls, first.lower, last.upper, work);
    SurfaceBounds chart_bounds;
    for (int axis = 0; axis < 3; ++axis) {
      chart_bounds.min[axis] = INFINITY;
      chart_bounds.max[axis] = -INFINITY;
    }
    for (const auto &control : original) {
      const auto uv = rounded_homogeneous_point(control, work);
      if (!uv) return {};
      for (int axis = 0; axis < 3; ++axis) {
        chart_bounds.min[axis] = std::min(chart_bounds.min[axis], std::nextafter((*uv)[axis], -INFINITY));
        chart_bounds.max[axis] = std::max(chart_bounds.max[axis], std::nextafter((*uv)[axis], INFINITY));
      }
    }
    // All retained pieces must stay inside the original spline trim. If a
    // piece also crosses a source trim, that trim needs its own root search.
    if (!projected_trim_contains_bounds(roof, chart_bounds, {2}, uv_tolerance, work) ||
        result.verification_visits >= max_verification_visits)
    {
      return {};
    }
    const Edge interval{0, 0, {}, first.parameter, last.parameter};
    const auto checked = check_parameter_curve(
        section->spatial, section->map, support, interval, tolerance / 4, nullptr, nullptr,
        max_verification_visits - result.verification_visits);
    result.verification_visits += checked.visited;
    if (checked.status != ParameterCurveStatus::Verified) return {};
    const auto plane_map = planar_parameter_curve(section->spatial, interval, plane, tolerance / 4);
    if (!plane_map) return {};
    for (size_t j : {i - 1, i}) {
      if (published[j]) continue;
      const auto &contact = contacts[j];
      published[j] = Id(result.events.size() + 1);
      result.events.push_back({published[j], contact.position, {contact.attachment}});
    }
    result.cuts.push_back({Id(result.cuts.size() + 1), section->spatial, interval.start, interval.end,
                           published[i - 1], published[i],
                           {{spline_face.id, false, std::make_shared<const Curve>(section->map), tolerance},
                            {plane_face.id, false, std::make_shared<const Curve>(*plane_map), tolerance}}});
  }
  result.spline_visits = options.max_spline_visits - work.visits;
  result.spline_coefficient_updates = options.max_spline_coefficient_updates - work.coefficients;
  result.junction_visits = options.max_junction_visits - work.predicates;
  return result;
}

/** Every ruling is parallel to a world axis, with the same weight at both
 * ends. A plane perpendicular to that axis fixes the projected profile. The
 * varying ruling widths give the chart coordinate V = N(U) / D(U), where N
 * is the weighted offset from the lower row and D is its positive width. */
std::optional<TranslatedRulingSection> axial_ruling_section(const Surface &support,
                                                           const Surface &plane,
                                                           ClipWork &work,
                                                           bool whole_chart = false)
{
  const auto axis = detail::axis_aligned_spline_ruling(support);
  if (!axis || plane.u[*axis] != 0 || plane.v[*axis] != 0) {
    return {};
  }
  using namespace detail::exact;
  const auto &spline = *support.spline;
  const int degree = spline.u_degree;
  if (degree >= detail::max_exact_spline_degree) {
    return {};
  }
  const int order = degree + 1;
  const double low = spline.u_knots.front(), high = spline.u_knots.back();
  const size_t count = spline.u_count;
  const long double sign = spline.poles[count][*axis] > spline.poles[0][*axis] ? 1 : -1;
  const double height = plane.origin[*axis];
  RationalBSplineCurve spatial{degree, spline.u_knots, {}, {}};
  RationalBSplineCurve map{order, {}, {}, {}};
  map.knots.assign(order + 1, low);
  map.knots.insert(map.knots.end(), order + 1, high);
  TranslatedRulingSection result;
  result.along = 0;
  const auto visit = [&]() { work.visit(); };
  std::vector<Expansion> denominator, numerator;
  for (size_t i = 0; i < count; ++i) {
    work.visit(3);
    Vec3 point = spline.poles[i];
    const double first = point[*axis], last = spline.poles[count + i][*axis];
    const double weight = spline.weights[i];
    const auto width = product_sum({{sign, last, weight}, {-sign, first, weight}});
    const auto offset = product_sum({{sign, height, weight}, {-sign, first, weight}});
    if (!width || width->back() <= 0 || !offset ||
        (whole_chart && !(std::min(first, last) < height && height < std::max(first, last))))
    {
      return {};
    }
    denominator.push_back(*width);
    numerator.push_back(*offset);
    point[*axis] = height;
    spatial.poles.push_back(point);
    spatial.weights.push_back(weight);
    result.world_controls.push_back(detail::exact_spline_control(point, weight, visit));
  }
  // In homogeneous UV space the three coefficients are U*D, N and D.
  // Multiplying by U elevates the Bernstein degree once. Apply the same
  // elevation to N and D, with their common divisor cleared.
  for (int i = 0; i <= order; ++i) {
    detail::ExactHomogeneousPoint control{{{0}, {0}, {0}, {0}}};
    const auto add = [&](int j, long double factor, double u) {
      if (!factor) {
        return true;
      }
      work.visit(3);
      const auto scale = product_sum({{factor, u}});
      if (!scale || !accumulate_scaled(control[1], numerator[j], factor) ||
          !accumulate_scaled(control[3], denominator[j], factor))
      {
        return false;
      }
      accumulate_product(control[0], denominator[j], *scale, 1, work);
      return true;
    };
    if (!add(i, order - i, low) || !add(i - 1, i, high)) {
      return {};
    }
    const auto weight = rounded_ratio(control[3], {static_cast<long double>(order)});
    const auto pole = rounded_homogeneous_point(control, work);
    if (!weight || *weight <= 0 || !pole) {
      return {};
    }
    map.poles.push_back(*pole);
    map.weights.push_back(*weight);
    result.chart_controls.push_back(std::move(control));
  }
  if (whole_chart) {
    // The isolated roots must still be checked on the original spatial
    // borders. Bound the rounded UV map's departure from the exact ratio
    // using its smallest positive weight and the chart coordinate ranges.
    const std::array extent{std::max(std::abs(low), std::abs(high)), 1.0};
    result.chart_error = 128 * std::numeric_limits<double>::epsilon() *
                         std::max(extent[0], extent[1]);
    const double minimum = *std::min_element(map.weights.begin(), map.weights.end());
    const long double scale = order;
    const auto budget = product_sum({{scale, minimum, result.chart_error}});
    if (!budget) {
      return {};
    }
    for (size_t i = 0; i < map.poles.size(); ++i) {
      work.visit(5);
      const auto &exact = result.chart_controls[i];
      auto weight_error = product_sum({{scale, map.weights[i]}});
      if (!weight_error || !accumulate_scaled(*weight_error, exact[3], -1)) {
        return {};
      }
      const int weight_sign = weight_error->back() < 0 ? -1 : 1;
      for (int axis = 0; axis < 2; ++axis) {
        auto numerator_error = product_sum({{scale, map.weights[i], map.poles[i][axis]}});
        if (!numerator_error || !accumulate_scaled(*numerator_error, exact[axis], -1)) {
          return {};
        }
        const int numerator_sign = numerator_error->back() < 0 ? -1 : 1;
        auto residual = *budget;
        if (!accumulate_scaled(residual, *numerator_error, -numerator_sign) ||
            !accumulate_scaled(residual, *weight_error, -weight_sign * extent[axis]) ||
            residual.back() < 0)
        {
          return {};
        }
      }
    }
  }
  const auto spatial_curve = bspline_curve(std::move(spatial));
  const auto chart_curve = bspline_curve(std::move(map));
  if (!spatial_curve || !chart_curve) {
    return {};
  }
  result.spatial = *spatial_curve;
  result.map = *chart_curve;
  return result;
}

/** Recover the original section of a saved spline/plane border using its
 * two supports. The generated edge must still use the original independent
 * chart coordinate and map to both supports over its entire native trim. */
std::optional<TranslatedRulingSection> saved_translated_ruling(
    const Edge &edge,
    const Curve &curve,
    const Curve &map,
    const Surface &spline,
    const Surface &plane,
    double tolerance,
    ClipWork &work)
{
  if (map.kind != CurveKind::BSpline || curve.kind != CurveKind::BSpline ||
      map.spline->degree > detail::max_exact_spline_degree ||
      curve.spline->degree > detail::max_exact_spline_degree ||
      !spline_has_exact_plane_incidence(*curve.spline, plane, work))
  {
    return {};
  }
  const auto domain = spline_domain(*spline.spline);
  if (!domain) return {};
  const SurfaceDomain chart{{(*domain)[0].min, (*domain)[1].min},
                            {(*domain)[0].max, (*domain)[1].max}};
  auto section = translated_ruling_section(*spline.spline, chart, plane, 0, tolerance, work);
  if (!section) section = translated_ruling_section(*spline.spline, chart, plane, 1, tolerance, work);
  if (!section) return {};
  const auto coordinate = affine_spline_axis(
      *map.spline, uniform_weights(*map.spline), section->along, work);
  if (!coordinate || !identity_spline_parameter_map(*coordinate, work)) return {};
  const size_t limit = std::min(work.predicates, size_t(8192));
  if (!limit) return {};
  const auto correspondence = check_parameter_curve(
      curve, map, spline, edge, tolerance / 4, nullptr, nullptr, limit);
  work.visit(correspondence.visited);
  if (correspondence.status != ParameterCurveStatus::Verified) return {};
  return section;
}

/** A transverse chart level belongs to a plane exactly when their two
 * homogeneous height polynomials are proportional on this section. */
bool translated_chart_level_matches(std::span<const detail::ExactHomogeneousPoint> controls,
                                     std::span<const Expansion> heights,
                                     int axis,
                                     double coordinate,
                                     ClipWork &work)
{
  size_t anchor = 0;
  while (anchor < heights.size() && heights[anchor].back() == 0) {
    work.visit();
    ++anchor;
  }
  if (anchor == heights.size()) return false;
  const auto offset = [&](size_t i) {
    auto value = controls[i][axis];
    work.visit();
    require(detail::exact::accumulate_scaled(value, controls[i][3], -coordinate),
            "Saved spline chart level exceeded exact arithmetic");
    return value;
  };
  const auto scale = offset(anchor);
  if (scale.back() == 0) return false;
  for (size_t i = 0; i < heights.size(); ++i) {
    Expansion difference{0};
    accumulate_product(difference, heights[i], scale, 1, work);
    accumulate_product(difference, heights[anchor], offset(i), -1, work);
    if (difference.back() != 0) return false;
  }
  return true;
}

bool cut_saved_translated_border(const Model &source,
                                 const Surface &support,
                                 const Surface &cutter,
                                 const TrimBorder &border,
                                 const SplinePlaneSectionCurve &section,
                                 const Edge &interval,
                                 const SplinePlaneIsoline *isoline,
                                 double tolerance,
                                 ClipWork &work,
                                 std::vector<Crossing> &hits)
{
  const Curve &map = section.parameter_curves[0];
  const int varying = map.u.x == 1 ? 0 : 1, fixed = 1 - varying;
  Vec3 direction{};
  direction[varying] = 1;
  if (support.kind != SurfaceKind::BSpline || border.spatial.kind != CurveKind::BSpline ||
      border.map.kind != CurveKind::BSpline || map.kind != CurveKind::Line ||
      map.u != direction || map.origin[varying] != 0 || map.origin.z != 0 ||
      section.tangent || section.spline_uv_error != 0)
  {
    return false;
  }
  const Surface *old_plane = nullptr;
  size_t spline_uses = 0, plane_uses = 0;
  for (const Face &face : source.faces) {
    const auto count_uses = [&](std::span<const Coedge> loop) {
      for (const Coedge &use : loop) {
        work.visit();
        if (use.edge != border.edge.id) continue;
        if (face.surface == support.id) {
          ++spline_uses;
        }
        else {
          ++plane_uses;
          old_plane = surface(source, face.surface);
        }
      }
    };
    count_uses(face.outer);
    for (const auto &hole : face.holes) {
      count_uses(hole);
    }
  }
  if (spline_uses != 1 || plane_uses != 1 || !old_plane ||
      old_plane->kind != SurfaceKind::Plane || old_plane->id == cutter.id)
  {
    return false;
  }
  const auto original = saved_translated_ruling(
      border.edge, border.spatial, border.map, support, *old_plane, tolerance, work);
  if (!original) return false;
  const auto &basis = *original->spatial.spline;
  const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
  const auto height = detail::exact_plane_height(cutter, [&]() { work.visit(); });
  const auto heights = [&]() {
    std::vector<Expansion> values;
    values.reserve(original->world_controls.size());
    for (const auto &control : original->world_controls) {
      values.push_back(height(control));
    }
    return values;
  };
  const auto world_point = [&](const SplinePlaneRoot &root) {
    return canonical_section_contact(restrict_section_controls(
        basis, original->world_controls, root.lower, root.upper, work), height, work);
  };
  const auto stays_near = [&](const SplinePlaneRoot &old_root, double a, double b, Vec3 point) {
    return interval.start < a && b < interval.end &&
           curve_interval_near_vertex(section.spatial, a, b, point, tolerance, work) &&
           curve_interval_near_vertex(
               border.spatial, old_root.lower, old_root.upper, point, tolerance, work);
  };
  const bool rounded_isoline = isoline && isoline->root.lower != isoline->root.upper;
  if (original->along != fixed) {
    // The new section uses the same independent parameter as the saved
    // edge. Find every true transverse crossing in those native units.
    if (rounded_isoline || !translated_chart_level_matches(
                               original->chart_controls, heights(), fixed, map.origin[fixed], work))
    {
      return false;
    }
    const auto roots = translated_section_border_roots(basis, original->world_controls, height, work);
    if (!roots) return false;
    std::vector<Crossing> retained;
    for (const auto &root : roots->roots) {
      if (root.upper < low || root.lower > high) continue;
      if (root.tangent || !(low < root.lower && root.upper < high)) return false;
      const auto point = world_point(root);
      if (!point || !stays_near(root, root.lower, root.upper, *point)) return false;
      Crossing hit{root.parameter, {border.edge.id, root.parameter}};
      hit.represented_point = *point;
      retained.push_back(std::move(hit));
    }
    hits.insert(hits.end(), retained.begin(), retained.end());
    return true;
  }

  // The new isoline fixes the independent coordinate of the original
  // border. That coordinate identifies at most one native split.
  const double t = map.origin[fixed];
  if (rounded_isoline &&
      (isoline->fixed_axis != fixed || isoline->root.parameter != t || isoline->root.tangent))
  {
    return false;
  }
  const SplinePlaneRoot root = rounded_isoline ? isoline->root : SplinePlaneRoot{t, t, t, false};
  if (root.upper < low || high < root.lower) return true;
  if (rounded_isoline && !(low < root.lower && root.upper < high)) return false;
  const auto point = world_point(root);
  const auto uv = rounded_homogeneous_point(restrict_section_controls(
      basis, original->chart_controls, t, t, work).front(), work);
  if (!point || !uv || (*uv)[fixed] != t) return false;
  double cut_t = (*uv)[varying];
  if (rounded_isoline) {
    // Verify that both original equations isolate the same algebraic
    // parameter. The rounded chart sample only proposes the other axis.
    const auto roots = translated_section_border_roots(basis, original->world_controls, height, work);
    if (!roots || std::none_of(roots->roots.begin(), roots->roots.end(), [&](const auto &r) {
          return !r.tangent && r.parameter == t && r.lower == root.lower && r.upper == root.upper;
        }))
    {
      return false;
    }
    const auto values = heights();
    const auto matches = [&](double v) {
      return translated_chart_level_matches(original->chart_controls, values, varying, v, work);
    };
    double a = cut_t, b = cut_t;
    bool matched = false;
    for (int step = 0; step <= 4 && !matched; ++step) {
      if (matches(a)) {
        cut_t = a;
        matched = true;
      }
      else if (b != a && matches(b)) {
        cut_t = b;
        matched = true;
      }
      a = std::nextafter(a, -INFINITY);
      b = std::nextafter(b, INFINITY);
    }
    if (!matched) return false;
  }
  if (!stays_near(root, cut_t, cut_t, *point)) return false;
  const Id endpoint = vertex_at_trim_end(border.edge, t);
  if (endpoint && vertex(source, endpoint)->position != *point) return false;
  Crossing hit{cut_t, {border.edge.id, t}};
  hit.represented_point = *point;
  hit.chart_corner = endpoint;
  if (rounded_isoline) hit.saved_section_root = root;
  hits.push_back(std::move(hit));
  return true;
}

std::optional<ReconciledTranslatedRoot> prove_saved_translated_root(
    const Edge &edge,
    const Curve &curve,
    const Curve &map,
    const Surface &spline,
    const Surface &old_plane,
    const Surface &cutter,
    const IntersectionEvent &authored,
    const IntersectionEvent &rounded,
    double tolerance,
    ClipWork &work)
{
  const auto original = saved_translated_ruling(edge, curve, map, spline, old_plane, tolerance, work);
  if (!original || !work.visits || !work.coefficients || !work.predicates) return {};
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(cutter, visit);
  const auto roots = translated_section_border_roots(
      *original->spatial.spline, original->world_controls, height, work);
  if (!roots || !work.visits || !work.coefficients || !work.predicates) return {};
  const auto [start, end] = std::minmax(edge.start, edge.end);
  const double t = authored.attachments.front().parameter;
  if (!(start < t && t < end)) return {};
  const SplinePlaneRoot *original_root = nullptr;
  for (const auto &root : roots->roots) {
    if (root.upper < start || end < root.lower) continue;
    if (root.parameter != t || root.tangent || original_root) return {};
    original_root = &root;
  }
  if (!original_root) return {};

  const auto &report = rounded.attachments.front();
  const auto stored = detail::intersect_spline_plane_with_work(
      curve, Edge{0, 0, {}, start, end}, cutter,
      {tolerance, work.visits, work.coefficients, true}, &work.predicates);
  work.visits -= stored.visited;
  work.coefficients -= stored.coefficient_updates;
  if (stored.status != SplinePlaneStatus::Complete || stored.roots.size() != 1 ||
      stored.roots.front().tangent)
  {
    return {};
  }
  const auto &root = stored.roots.front();
  if (report.rounded_spline_root &&
      (root.parameter != report.parameter || root.lower != report.rounded_spline_root->lower ||
       root.upper != report.rounded_spline_root->upper))
  {
    return {};
  }
  const double low = std::min({original_root->lower, report.parameter, root.lower});
  const double high = std::max({original_root->upper, report.parameter, root.upper});
  if (!(start < low && high < end)) return {};
  for (double parameter : {start, end}) {
    const auto original_sign = height(restrict_section_controls(
        *original->spatial.spline, original->world_controls, parameter, parameter, work).front()).back();
    const auto stored_sign = height(exact_spline_position(*curve.spline, parameter, work)).back();
    if (!original_sign || !stored_sign || (original_sign > 0) != (stored_sign > 0)) return {};
  }
  const auto point = canonical_section_contact(restrict_section_controls(
      *original->spatial.spline, original->world_controls, original_root->lower,
      original_root->upper, work), height, work);
  if (!point || length(*point - authored.position) > tolerance / 16 ||
      length(*point - rounded.position) > tolerance / 16 ||
      !curve_interval_near_vertex(curve, low, high, *point, tolerance, work))
  {
    return {};
  }
  return ReconciledTranslatedRoot{*point, low, high};
}

bool axial_wall_border_within(const TrimBorder &border,
                              int axis,
                              double limit,
                              int side,
                              ClipWork &work)
{
  const Curve &curve = border.spatial;
  const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
  if (curve.kind == CurveKind::Line) {
    for (const double parameter : {low, high}) {
      const auto sign = chart_coordinate_side(curve, parameter, axis, limit, work);
      if (!sign || *sign * side < 0) {
        return false;
      }
    }
    return true;
  }
  if (!curve.spline || curve.spline->degree > detail::max_exact_spline_degree) {
    return false;
  }
  const auto &spline = *curve.spline;
  if (std::ranges::all_of(spline.poles, [&](Vec3 point) {
        work.visit();
        return side > 0 ? point[axis] >= limit : point[axis] <= limit;
      }))
  {
    return true;
  }
  for (double start = low; start < high;) {
    work.visit();
    const auto knot = std::upper_bound(spline.knots.begin(), spline.knots.end(), start);
    if (knot == spline.knots.end()) {
      return false;
    }
    const double end = std::min(high, *knot);
    auto span = homogeneous_bernstein_span(spline, start, end, work);
    for (int i = 0; i <= spline.degree; ++i) {
      work.visit();
      auto &ordinate = span[i][axis];
      if (span[i][3].back() <= 0 ||
          !detail::exact::accumulate_scaled(ordinate, span[i][3], -limit) ||
          ordinate.back() * side < 0)
      {
        return false;
      }
    }
    start = end;
  }
  return true;
}

/** A monotone profile leaves a planar cap at its single isolated root.
 * Accept its rounded native anchor only when the endpoint enclosure
 * cannot meet any independent planar border. */
std::optional<int> axial_tail_planar_cap_axis(const Curve &section,
                                               const FaceTrim &wall,
                                               const SurfaceDomain &chart,
                                               double parameter,
                                               const Vertex &anchor,
                                               bool incoming,
                                               double tolerance,
                                               ClipWork &work)
{
  const auto &poles = section.spline->poles;
  for (const int axis : {wall.projection->axis(0), wall.projection->axis(1)}) {
    const double limit = anchor.position[axis];
    const auto coordinate = [&](Vec3 p) { return p[axis]; };
    const bool increasing = coordinate(poles.front()) < coordinate(poles.back());
    work.visit(poles.size());
    if (coordinate(poles.front()) == coordinate(poles.back()) ||
        !(increasing ? std::ranges::is_sorted(poles, std::less{}, coordinate) :
                       std::ranges::is_sorted(poles, std::greater{}, coordinate)))
    {
      continue;
    }
    const auto incident = [&](const TrimBorder &border) {
      return std::ranges::find(border.edge.vertices, anchor.id) != border.edge.vertices.end();
    };
    const auto cap = [&](const TrimBorder &border) {
      return incident(border) && border.spatial.kind == CurveKind::Line &&
             border.spatial.origin[axis] == limit && border.spatial.u[axis] == 0;
    };
    if (!std::ranges::any_of(wall.borders, cap)) {
      continue;
    }
    const int side = incoming == increasing ? 1 : -1;
    if (!std::ranges::all_of(wall.borders, [&](const TrimBorder &border) {
          return axial_wall_border_within(border, axis, limit, side, work);
        }) ||
        !work.visits || !work.coefficients || !work.predicates)
    {
      continue;
    }
    Surface fence;
    fence.origin[axis] = limit;
    fence.u[(axis + 1) % 3] = 1;
    fence.v[(axis + 2) % 3] = 1;
    const Edge domain{0, 0, {}, chart.min[0], chart.max[0]};
    const auto crossing = detail::intersect_spline_plane_with_work(
        section, domain, fence, {tolerance, work.visits, work.coefficients, true},
        &work.predicates);
    work.visits -= crossing.visited;
    work.coefficients -= crossing.coefficient_updates;
    if (crossing.status != SplinePlaneStatus::Complete || crossing.roots.size() != 1 ||
        crossing.roots.front().tangent)
    {
      continue;
    }
    const auto &root = crossing.roots.front();
    const auto tip = bound_trim_curve(
        section, std::min(root.lower, parameter), std::max(root.upper, parameter), work);
    const double rounding = 1024 * std::numeric_limits<double>::epsilon() *
                            std::max(1., length(anchor.position));
    if (!tip || !bounds_near_vertex(*tip, anchor.position, std::min(rounding, tolerance / 16))) {
      continue;
    }
    if (std::ranges::all_of(wall.borders, [&](const TrimBorder &border) {
          if (incident(border)) {
            return true;
          }
          const auto extent = bound_trim_curve(
              border.spatial, border.edge.start, border.edge.end, work);
          return extent && disjoint_bounds(*tip, *extent, tolerance);
        }))
    {
      return axis;
    }
  }
  return {};
}

/** A monotone ordinate orders every original plane hit along the section.
 * When an uncovered interval has no other border contact, membership at
 * one point on its exact chart lift classifies that whole interval. */
bool axial_tail_misses_spline_trim(const TranslatedRulingSection &section,
                                   const BoundaryPlaneIntersections &boundary,
                                   const FaceTrim &trim,
                                   const Edge &rim,
                                   const Vertex &anchor,
                                   const std::array<int, 2> &projection,
                                   double start,
                                   double end,
                                   double tolerance,
                                   ClipWork &work)
{
  if (boundary.status != BoundaryPlaneStatus::Resolved || boundary.coincident_edges.size() != 1 ||
      boundary.coincident_edges.front() != rim.id ||
      std::ranges::find(boundary.events, anchor.id, &IntersectionEvent::vertex) ==
          boundary.events.end())
  {
    return false;
  }
  const auto &poles = section.spatial.spline->poles;
  const bool clear = std::ranges::any_of(projection, [&](int axis) {
    const auto coordinate = [axis](Vec3 p) { return p[axis]; };
    const double first = coordinate(poles.front()), last = coordinate(poles.back());
    work.visit(poles.size());
    if (first == last ||
        !(first < last ? std::ranges::is_sorted(poles, std::less{}, coordinate) :
                         std::ranges::is_sorted(poles, std::greater{}, coordinate)))
    {
      return false;
    }
    const int away = ((first < last) == (start < end)) ? 1 : -1;
    return std::ranges::all_of(boundary.events, [&](const IntersectionEvent &event) {
      work.visit();
      return event.vertex == anchor.id ||
             away * ((long double)coordinate(anchor.position) - coordinate(event.position)) > tolerance;
    });
  });
  if (!clear) {
    return false;
  }
  const double sample = std::midpoint(start, end);
  const auto original = restrict_section_controls(*section.map.spline, section.chart_controls,
                                                  sample, sample, work);
  const auto uv = rounded_homogeneous_point(original.front(), work);
  if (!uv) {
    return false;
  }
  const auto location = trim.classifier.classify_enclosure(
      {std::nextafter(uv->x, -INFINITY), std::nextafter(uv->y, -INFINITY)},
      {std::nextafter(uv->x, INFINITY), std::nextafter(uv->y, INFINITY)}, work.predicates);
  work.visit(location.visited);
  return location.status == UVArrangementStatus::Success && !location.inside;
}

/** A coincident native coedge needs no new cut if both continuations of the
 * exact axial section stay outside the finite faces. */
bool shared_axial_rim_covers_plane(const Model &source,
                                   const Face &spline_face,
                                   const Surface &support,
                                   const SurfaceDomain &chart,
                                   const Face &plane_face,
                                   const Surface &plane,
                                   const BoundaryPlaneOptions &options,
                                   size_t edges_left,
                                   size_t &verification_left,
                                   ClipWork &work)
{
  const auto saved = std::ranges::find_if(spline_face.outer, [&](const Coedge &use) {
    work.visit();
    return std::ranges::find(plane_face.outer, use.edge, &Coedge::edge) != plane_face.outer.end();
  });
  if (saved == spline_face.outer.end() || !saved->parameter_curve ||
      !saved->parameter_curve->spline || !verification_left)
  {
    return false;
  }
  const Edge &rim = *edge(source, saved->edge);
  const Curve &spatial = *curve(source, rim.curve), &map = *saved->parameter_curve;
  if (!spatial.spline || !spline_has_exact_plane_incidence(*spatial.spline, plane, work)) {
    return false;
  }
  const auto section = axial_ruling_section(support, plane, work);
  if (!section) {
    return false;
  }
  std::array ends{0, 1};
  std::array u{evaluate(map, rim.start).x, evaluate(map, rim.end).x};
  if (u[1] < u[0]) {
    std::swap(ends[0], ends[1]);
    std::swap(u[0], u[1]);
  }
  const auto &poles = map.spline->poles;
  work.visit(poles.size());
  const bool increasing = poles.front().x < poles.back().x;
  if (!(chart.min[0] <= u[0] && u[0] < u[1] && u[1] <= chart.max[0]) ||
      std::adjacent_find(poles.begin(), poles.end(), [&](Vec3 a, Vec3 b) {
        return increasing ? a.x >= b.x : a.x <= b.x;
      }) != poles.end())
  {
    return false;
  }
  const double tolerance = options.tolerance.distance;
  const auto fit = check_parameter_curve(spatial, map, support, rim, tolerance / 4,
                                         nullptr, nullptr, verification_left);
  verification_left -= fit.visited;
  if (fit.status != ParameterCurveStatus::Verified) {
    return false;
  }
  const auto wall = prepare_trim(source, plane_face, plane, nullptr, edges_left, tolerance, work,
                                 true);
  Curve projected;
  size_t visits = 0;
  if (!detail::project_planar_arc(section->spatial, plane,
                                  {wall.projection->axis(0), wall.projection->axis(1)},
                                  projected, visits, work.predicates))
  {
    return false;
  }
  work.visit(visits);
  std::array<double, 2> interior;
  std::array<std::optional<int>, 2> cap_axes;
  std::optional<BoundaryPlaneIntersections> roof_boundary;
  std::optional<FaceTrim> roof;
  const auto misses_roof = [&](const Vertex &anchor, double start, double end) {
    if (!roof_boundary) {
      auto policy = options;
      policy.max_spline_visits = work.visits;
      policy.max_spline_coefficient_updates = work.coefficients;
      // The plain boundary query reports its spline work. It does not run
      // mapped planar rim predicates or consume their attachment budget.
      roof_boundary = intersect_face_boundaries_plane(
          source, std::span(&spline_face.id, 1), plane, policy);
      work.visits -= roof_boundary->spline_visits;
      work.coefficients -= roof_boundary->spline_coefficient_updates;
      roof = prepare_trim(source, spline_face, support, &chart, edges_left, tolerance, work);
    }
    return axial_tail_misses_spline_trim(
        *section, *roof_boundary, *roof, rim, anchor,
        {wall.projection->axis(0), wall.projection->axis(1)}, start, end, tolerance, work);
  };
  const double center = std::midpoint(u[0], u[1]);
  for (int end = 0; end < 2; ++end) {
    const Vertex &anchor = *vertex(source, rim.vertices[ends[end]]);
    if (!curve_interval_near_vertex(section->spatial, u[end], u[end], anchor.position,
                                    tolerance, work))
    {
      return false;
    }
    interior[end] = center;
    while (!curve_interval_near_vertex(section->spatial, u[end], interior[end], anchor.position,
                                        tolerance, work))
    {
      const double next = std::midpoint(u[end], interior[end]);
      if (next == u[end] || next == interior[end]) {
        return false;
      }
      interior[end] = next;
    }
    const double far = end == 0 ? chart.min[0] : chart.max[0];
    if (u[end] == far) {
      continue;
    }
    cap_axes[end] = axial_tail_planar_cap_axis(
        section->spatial, wall, chart, u[end], anchor, end == 0, tolerance, work);
    if (cap_axes[end])
    {
      continue;
    }
    const auto has_coincident_neighbor = [&](const std::vector<Coedge> &loop) {
      return std::ranges::any_of(loop, [&](const Coedge &use) {
        work.visit();
        if (use.edge == rim.id) {
          return false;
        }
        const Edge &border = *edge(source, use.edge);
        if (std::ranges::find(border.vertices, anchor.id) == border.vertices.end()) {
          return false;
        }
        const Curve &carrier = *curve(source, border.curve);
        return carrier.spline ? spline_has_exact_plane_incidence(*carrier.spline, plane, work) :
                               carrier.kind == CurveKind::Line &&
                                   detail::exact::line_plane_sign(plane, carrier, border.start) == 0 &&
                                   detail::exact::line_plane_sign(plane, carrier, border.end) == 0;
      });
    };
    const bool adjoining_roof_rim = has_coincident_neighbor(spline_face.outer) ||
                                    std::ranges::any_of(spline_face.holes, has_coincident_neighbor);
    // A second coincident coedge already rules out the single-rim roof
    // proof. Otherwise the complete boundary query can settle this tail
    // before comparing two nearly coincident planar curves.
    if (!adjoining_roof_rim && misses_roof(anchor, u[end], far)) {
      continue;
    }
    const Edge tail{0, 0, {anchor.id, 0}, u[end], far};
    bool outside_wall = false;
    if (std::ranges::all_of(wall.borders, [&](const TrimBorder &border) {
          return detail::fitted_uv_interiors_separate(projected, tail, border.map, border.edge,
                                                       work.predicates, true);
        }))
    {
      const Vec3 midpoint = evaluate(projected, std::midpoint(u[end], far));
      const auto outside = wall.classifier.classify({midpoint.x, midpoint.y}, uv_tolerance,
                                                     work.predicates);
      work.visit(outside.visited);
      outside_wall = outside.status == UVArrangementStatus::Success && !outside.inside;
    }
    if (!outside_wall) {
      return false;
    }
  }
  // On the shared interval, allow contact with neighboring borders only
  // inside their existing endpoint enclosures. Other borders must clear
  // the entire section, including both ends.
  return interior[0] < interior[1] &&
         std::ranges::all_of(wall.borders, [&](const TrimBorder &border) {
           if (border.edge.id == rim.id) {
             return true;
           }
           Edge trace{0, 0, {}, u[0], u[1]};
           for (int end = 0; end < 2; ++end) {
             const Id anchor = rim.vertices[ends[end]];
             if (std::ranges::find(border.edge.vertices, anchor) == border.edge.vertices.end()) {
               continue;
             }
             if (cap_axes[end] && border.spatial.kind == CurveKind::Line &&
                 border.spatial.u[*cap_axes[end]] == 0)
             {
               // The unique crossing of this cap is the saved endpoint.
               return true;
             }
             (end == 0 ? trace.start : trace.end) = interior[end];
           }
           return detail::fitted_uv_interiors_separate(
               projected, trace, border.map, border.edge, work.predicates, true);
         });
}

/** Reuse a plane-incident spline rim when it spans the entire projection of
 * the trimmed axial surface. Each positive-width ruling has at most one
 * point on the plane, so the same section cannot make another cut on this
 * face. The finite planar outline must contain the complete section. */
std::optional<detail::SplinePlaneFaceCuts> collect_contained_axial_rim(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    BoundaryPlaneOptions options,
    size_t edges_left,
    size_t &verification_left,
    ClipWork &work)
{
  Id rim_id = 0;
  for (const Coedge &use : spline_face.outer) {
    work.visit();
    const Curve &carrier = *curve(source, edge(source, use.edge)->curve);
    if (carrier.spline && use.parameter_curve && use.parameter_curve->spline &&
        spline_has_exact_plane_incidence(*carrier.spline, plane, work))
    {
      if (rim_id) {
        return {};
      }
      rim_id = use.edge;
    }
  }
  if (!rim_id || !verification_left) {
    return {};
  }
  const auto section = axial_ruling_section(support, plane, work);
  if (!section) {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  const auto spline_trim = prepare_trim(source, spline_face, support, &chart, edges_left, tolerance,
                                        work);
  const auto rim = std::ranges::find_if(spline_trim.borders, [&](const TrimBorder &border) {
    return border.edge.id == rim_id;
  });
  if (rim == spline_trim.borders.end() || !rim->map.spline) {
    return {};
  }
  const Edge &edge = rim->edge;
  const Vec3 first = evaluate(rim->map, edge.start), last = evaluate(rim->map, edge.end);
  const auto [low, high] = std::minmax(first.x, last.x);
  const auto &map = *rim->map.spline;
  const auto map_domain = spline_domain(map);
  if (!(chart.min[0] <= low && low < high && high <= chart.max[0]) || !map_domain ||
      std::minmax(edge.start, edge.end) != std::minmax(map_domain->min, map_domain->max))
  {
    return {};
  }
  // Positive weights and strictly ordered chart controls cover the U
  // interval once. The endpoints of every other affine border bound its
  // whole contribution, including when the native carrier has been split.
  const bool increasing = map.poles.front().x < map.poles.back().x;
  work.visit(map.poles.size());
  if (std::adjacent_find(map.poles.begin(), map.poles.end(), [&](Vec3 a, Vec3 b) {
        return increasing ? a.x >= b.x : a.x <= b.x;
      }) != map.poles.end() ||
      !std::ranges::all_of(spline_trim.borders, [&](const TrimBorder &border) {
        if (border.edge.id == rim_id) {
          return true;
        }
        if (border.map.kind != CurveKind::Line && !straight_spline(border.map)) {
          return false;
        }
        for (double t : {border.edge.start, border.edge.end}) {
          const auto lower = chart_coordinate_side(border.map, t, 0, low, work);
          const auto upper = chart_coordinate_side(border.map, t, 0, high, work);
          if (!lower || !upper || *lower < 0 || *upper > 0) {
            return false;
          }
        }
        return true;
      }))
  {
    return {};
  }
  std::array<Vec3, 2> positions;
  for (int end = 0; end < 2; ++end) {
    const double t = end_parameter(edge, end);
    const Vec3 uv = end == 0 ? first : last;
    positions[end] = vertex(source, edge.vertices[end])->position;
    if (chart_coordinate_side(rim->map, t, 0, uv.x, work) != 0 ||
        !curve_interval_near_vertex(section->spatial, uv.x, uv.x, positions[end],
                                    tolerance / 16, work) ||
        !curve_interval_near_vertex(section->map, uv.x, uv.x, uv, uv_tolerance, work))
    {
      return {};
    }
  }
  const auto fit = check_parameter_curve(rim->spatial, rim->map, support, edge, tolerance / 4,
                                         nullptr, nullptr, verification_left);
  verification_left -= fit.visited;
  if (fit.status != ParameterCurveStatus::Verified) {
    return {};
  }
  const auto wall = prepare_trim(source, plane_face, plane, nullptr, edges_left, tolerance, work,
                                 true);
  const auto inside_wall = [&](const Curve &curve, double start, double end) {
    const auto bounds = bound_trim_curve(curve, start, end, work);
    return bounds && section_matches_planar_trim(curve, {start, end}, *bounds, wall, tolerance,
                                                  /*inside=*/true, work);
  };
  if (!inside_wall(section->spatial, low, high) ||
      !inside_wall(rim->spatial, std::min(edge.start, edge.end), std::max(edge.start, edge.end)))
  {
    return {};
  }
  options.max_spline_visits = work.visits;
  options.max_spline_coefficient_updates = work.coefficients;
  const auto boundary = intersect_face_boundaries_plane(
      source, std::span(&spline_face.id, 1), plane, options);
  work.visits -= boundary.spline_visits;
  work.coefficients -= boundary.spline_coefficient_updates;
  if (boundary.status != BoundaryPlaneStatus::Resolved ||
      boundary.coincident_edges != std::vector<Id>{edge.id} ||
      std::ranges::any_of(boundary.events, [&](const IntersectionEvent &event) {
        return event.vertex != edge.vertices[0] && event.vertex != edge.vertices[1];
      }) ||
      !std::ranges::all_of(edge.vertices, [&](Id vertex) {
        return std::ranges::find(boundary.events, vertex, &IntersectionEvent::vertex) !=
               boundary.events.end();
      }))
  {
    return {};
  }
  const auto plane_map = planar_parameter_curve(rim->spatial, edge, plane, tolerance / 4);
  if (!plane_map) {
    return {};
  }
  detail::SplinePlaneFaceCuts result;
  for (int end = 0; end < 2; ++end) {
    result.events.push_back(
        {Id(end + 1), positions[end], {{edge.id, end_parameter(edge, end)}}, edge.vertices[end]});
  }
  result.cuts.push_back({1, rim->spatial, edge.start, edge.end, 1, 2,
                         {{spline_face.id, rim->original->reversed,
                           rim->original->parameter_curve, tolerance, true},
                          {plane_face.id, false, std::make_shared<const Curve>(*plane_map),
                           tolerance, false}},
                         edge.id});
  return result;
}

std::optional<detail::SplinePlaneFaceCuts> collect_axial_rim_in_planar_triangle(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    int axis,
    size_t edges_left,
    size_t &verification_left,
    double tolerance,
    ClipWork &work);

std::optional<detail::SplinePlaneFaceCuts> collect_axial_rim_with_planar_endpoint(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    BoundaryPlaneOptions options,
    size_t edges_left,
    size_t &verification_left,
    ClipWork &work);

std::optional<detail::SplinePlaneFaceCuts> recover_ruled_plane_section(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    BoundaryPlaneOptions options,
    const SplinePlaneSectionCurves &unresolved,
    size_t max_verification_visits,
    size_t max_cuts)
{
  if (unresolved.discovery.visited >= options.max_spline_visits ||
      unresolved.discovery.coefficient_updates >= options.max_spline_coefficient_updates ||
      unresolved.verification_visits >= max_verification_visits)
    return {};
  ClipWork work{options.max_spline_visits - unresolved.discovery.visited,
                options.max_spline_coefficient_updates - unresolved.discovery.coefficient_updates,
                options.max_junction_visits};
  const double tolerance = options.tolerance.distance;
  const auto projection = plane_projection(plane);
  size_t verification_left = max_verification_visits - unresolved.verification_visits;
  size_t edges = options.max_edges;
  std::optional<FaceTrim> spline_trim;
  std::optional<SurfaceBounds> bounds;
  const auto prepare_spline_trim = [&]() -> const FaceTrim & {
    if (!spline_trim) {
      spline_trim = prepare_trim(source, spline_face, support, &chart, edges, tolerance, work);
    }
    return *spline_trim;
  };
  const auto bound_spline_trim = [&]() -> const std::optional<SurfaceBounds> & {
    if (!bounds) {
      bounds = bound_trim_outline(
          std::span(prepare_spline_trim().borders).first(spline_face.outer.size()), work, true);
    }
    return bounds;
  };
  const auto &spline = *support.spline;
  if (chart.min == SurfaceUV{spline.u_knots.front(), spline.v_knots.front()} &&
      chart.max == SurfaceUV{spline.u_knots.back(), spline.v_knots.back()})
  {
    const auto axis = detail::axis_aligned_spline_ruling(support);
    if (axis && plane.u[*axis] == 0 && plane.v[*axis] == 0)
    {
      const bool shares_spline_rim = std::ranges::any_of(spline_face.outer, [&](const Coedge &use) {
        work.visit();
        return use.parameter_curve && use.parameter_curve->spline &&
               std::ranges::find(plane_face.outer, use.edge, &Coedge::edge) != plane_face.outer.end();
      });
      // Leave the existing section discovery budget available if the saved
      // rim cannot account for the entire trim. With the same native rim on
      // both faces, prioritize checking its two continuations.
      size_t attachment_allowance = std::min(work.predicates / 8, size_t(131072));
      if (shares_spline_rim) {
        attachment_allowance = std::max(
            attachment_allowance, std::min(work.predicates - work.predicates / 8, size_t(32768)));
      }
      const ClipWork allowance{work.visits / 4, work.coefficients / 4,
                               attachment_allowance};
      ClipWork rim_work = allowance;
      const size_t fit_allowance = std::min(verification_left / 4, size_t(8192));
      size_t fit_left = fit_allowance;
      std::optional<detail::SplinePlaneFaceCuts> saved;
      try {
        if (shared_axial_rim_covers_plane(source, spline_face, support, chart, plane_face, plane,
                                           options, edges, fit_left, rim_work))
        {
          saved.emplace();
        }
        else if (max_cuts && options.max_events >= 2) {
          saved = collect_contained_axial_rim(source, spline_face, support, chart, plane_face, plane,
                                              options, edges, fit_left, rim_work);
          if (!saved && plane_face.outer.size() == 3 && plane_face.holes.empty()) {
            saved = collect_axial_rim_in_planar_triangle(
                source, spline_face, support, chart, plane_face, plane, *axis, edges, fit_left,
                tolerance, rim_work);
          }
          if (!saved) {
            saved = collect_axial_rim_with_planar_endpoint(
                source, spline_face, support, chart, plane_face, plane, options, edges, fit_left,
                rim_work);
          }
        }
      }
      catch (const std::runtime_error &) {
        // The regular section clipper can still resolve other trim layouts.
      }
      work.visits -= allowance.visits - rim_work.visits;
      work.coefficients -= allowance.coefficients - rim_work.coefficients;
      work.visit(allowance.predicates - rim_work.predicates);
      verification_left -= fit_allowance - fit_left;
      if (saved) {
        saved->spline_visits = options.max_spline_visits - work.visits;
        saved->spline_coefficient_updates = options.max_spline_coefficient_updates - work.coefficients;
        saved->junction_visits = options.max_junction_visits - work.predicates;
        saved->verification_visits = max_verification_visits - verification_left;
        return saved;
      }
    }
    if (const auto axial = axial_ruling_section(support, plane, work, true)) {
      const std::array interval{chart.min[0], chart.max[0]};
      const Edge trim{0, 0, {}, interval[0], interval[1]};
      const auto map = planar_parameter_curve(axial->spatial, trim, plane, tolerance / 4);
      if (map && verification_left) {
        const auto proof = check_parameter_curve(axial->spatial,
                                                 axial->map,
                                                 support,
                                                 trim,
                                                 tolerance / 4,
                                                 nullptr,
                                                 nullptr,
                                                 verification_left);
        verification_left -= std::min(verification_left, std::max(size_t(1), proof.visited));
        if (proof.status == ParameterCurveStatus::Verified) {
          SplinePlaneSectionCurves sections;
          sections.discovery.status = SplinePlaneStatus::Complete;
          sections.discovery.state = SplinePlaneSectionState::Curved;
          sections.verification_visits = max_verification_visits - verification_left;
          sections.curves.push_back(
              {interval, false, axial->spatial, {axial->map, *map}, axial->chart_error});
          auto remaining = options;
          remaining.max_spline_visits = work.visits;
          remaining.max_spline_coefficient_updates = work.coefficients;
          remaining.max_junction_visits = work.predicates / 4;
          if (remaining.max_junction_visits) {
            try {
              auto clipped = clip_spline_sections(source,
                                                  {&spline_face, &plane_face},
                                                  {&support, &plane},
                                                  {&chart, nullptr},
                                                  sections,
                                                  remaining,
                                                  max_cuts,
                                                  false,
                                                  {},
                                                  verification_left);
              clipped.spline_visits += options.max_spline_visits - work.visits;
              clipped.spline_coefficient_updates +=
                  options.max_spline_coefficient_updates - work.coefficients;
              clipped.junction_visits += options.max_junction_visits - work.predicates;
              return clipped;
            }
            catch (const std::runtime_error &) {
              // A fitted section still needs a complete decision on both trims.
              work.visit(remaining.max_junction_visits);
            }
          }
        }
      }
    }
  }
  const std::array degrees{spline.u_degree, spline.v_degree};
  const std::array counts{spline.u_count, spline.v_count};
  for (int axis = 0; axis < 2; ++axis) {
    auto section_chart = chart;
    std::optional<RationalBSplineSurface> patch;
    if (degrees[axis] == 1 && counts[axis] > 2 &&
        counts[1 - axis] == size_t(degrees[1 - axis] + 1))
    {
      if (!bound_spline_trim()) return {};
      patch = active_ruled_span(spline, section_chart, *bounds, axis, work);
    }
    const auto &section_spline = patch ? *patch : spline;
    auto section = ruled_plane_section(section_spline, support, section_chart, plane, projection,
                                       axis, tolerance, verification_left, work);
    if (!section)
      section = ruled_diagonal_plane_section(section_spline, support, section_chart, plane,
                                            projection, axis, tolerance, verification_left, work);
    if (!section) continue;
    const auto &trim = prepare_spline_trim();
    const auto plane_trim = prepare_trim(source, plane_face, plane, nullptr, edges, tolerance, work);
    bool plane_contains_section = false;
    std::optional<std::vector<Crossing>> roof_hits, rim_hits;
    const auto collect_crossing = [&](const TrimBorder &border,
                                      std::optional<RuledTrimLocation> location) {
      return roof_hits->size() < options.max_events &&
             collect_ruled_border_crossing(*section, plane, border, axis, location,
                                           section_spline, tolerance, work, *roof_hits);
    };
    if (section->isoline) {
      const auto &isoline = *section->isoline;
      const auto prove_crossing = [&](const TrimBorder &border, double offset) {
        return matches_clamped_spline_border(border, offset, *support.spline, chart, axis, work) ||
               ruled_section_meets_border(*section, plane, border, offset,
                                          isoline.root.parameter, work);
      };
      if (!stable_spline_strip_borders(trim, isoline, work, prove_crossing)) {
        roof_hits.emplace();
        const auto collect_isoline_crossing = [&](const TrimBorder &border, double offset) {
          return collect_crossing(border, RuledTrimLocation{offset, isoline.root.parameter});
        };
        if (!stable_spline_strip_borders(trim, isoline, work, collect_isoline_crossing))
          return {};
      }
      if (!ruled_plane_trim_matches(*section, plane_trim, tolerance, work))
        return {};
    }
    else {
      if (!bound_spline_trim()) return {};
      const auto prove_crossing = [&](const TrimBorder &border,
                                      std::optional<RuledTrimLocation> location) {
        if (!location) return false;
        const auto [offset, ideal] = *location;
        const auto &map = section->fitted.parameter_curves[0];
        work.visit();
        return product_sum_sign({{map.origin[axis]}, {map.u[axis], offset}, {-ideal}}) == 0 &&
               ruled_section_meets_border(*section, plane, border, offset, ideal, work);
      };
      if (!stable_diagonal_strip_borders(trim, *section, axis, work, prove_crossing)) {
        roof_hits.emplace();
        if (!stable_diagonal_strip_borders(trim, *section, axis, work, collect_crossing))
          return {};
      }
      plane_contains_section = diagonal_section_inside_plane(
          *section, *bounds, plane_trim, 1 - axis, tolerance, work);
      if (!plane_contains_section) {
        rim_hits = diagonal_section_rim_hits(source, plane_face, *support.spline, *section,
                                            *bounds, plane_trim, 1 - axis, tolerance,
                                            options.max_events, work);
        if (!rim_hits) return {};
      }
    }
    SplinePlaneSectionCurves sections;
    sections.discovery.status = SplinePlaneStatus::Complete;
    sections.discovery.state = SplinePlaneSectionState::Curved;
    sections.verification_visits = max_verification_visits - verification_left;
    sections.curves.push_back(std::move(section->fitted));
    const size_t visits = options.max_spline_visits - work.visits;
    const size_t coefficients = options.max_spline_coefficient_updates - work.coefficients;
    const size_t predicates = options.max_junction_visits - work.predicates;
    options.max_spline_visits = work.visits;
    options.max_spline_coefficient_updates = work.coefficients;
    options.max_junction_visits = work.predicates;
    auto clipped = clip_spline_sections(
        source, {&spline_face, &plane_face}, {&support, &plane}, {&chart, nullptr},
        sections, options, max_cuts, plane_contains_section,
        {roof_hits ? &*roof_hits : nullptr, rim_hits ? &*rim_hits : nullptr},
        verification_left);
    clipped.spline_visits += visits;
    clipped.spline_coefficient_updates += coefficients;
    clipped.junction_visits += predicates;
    return clipped;
  }
  return {};
}

}  // namespace

std::optional<detail::LineSplineContact> detail::affine_isoline_line_contact(
    const RationalBSplineSurface &spline,
    const Surface &plane,
    const RoundedIsolineRoot &root,
    Vec3 uv,
    const Curve &rim,
    const Edge &trim,
    double tolerance,
    size_t &remaining)
{
  if (root.varying_axis < 0 || root.varying_axis > 1 || root.projection_axis < 0 ||
      root.projection_axis > 2 || plane.kind != SurfaceKind::Plane || uv.z != 0 ||
      !(root.lower < root.upper) || std::nextafter(root.lower, INFINITY) != root.upper)
  {
    return {};
  }
  ClipWork work{0, 0, remaining};
  const auto visit = [&]() { work.visit(); };
  const auto prove = [&]() -> std::optional<LineSplineContact> {
    const auto domain = spline_domain(spline);
    if (!domain || root.projection_axis != plane_projection(plane).omitted) {
      return {};
    }
    const int fixed = root.varying_axis, along = 1 - fixed;
    const SurfaceDomain chart{{(*domain)[0].min, (*domain)[1].min},
                              {(*domain)[0].max, (*domain)[1].max}};
    if (!affine_rounded_isoline_family(spline, fixed, chart, work)) {
      return {};
    }

    const auto height = exact_plane_height(plane, visit);
    std::array<ExactAffineFraction, 2> fractions;
    std::array<ExactHomogeneousPoint, 2> ends;
    for (int end = 0; end < 2; ++end) {
      auto controls = exact_isoline_span_controls(
          spline, fixed, end == 0 ? chart.min[along] : chart.max[along],
          root.lower, root.upper, visit);
      if (!controls || controls->size() != 2) {
        return {};
      }
      const std::array heights{height(controls->front()), height(controls->back())};
      const auto fraction = affine_bernstein_fraction(heights, visit);
      const auto parameter = fraction ?
                                 rounded_affine_parameter(*fraction, root.lower, root.upper) :
                                 std::nullopt;
      if (!parameter || parameter->parameter != uv[fixed] || parameter->lower != root.lower ||
          parameter->upper != root.upper)
      {
        return {};
      }
      auto point = exact_spline_at_affine_fraction(std::move(*controls), *fraction, visit);
      if (!point) {
        return {};
      }
      fractions[end] = *fraction;
      ends[end] = std::move(*point);
    }
    // The two ends must share one exact fixed-coordinate root. Equality of
    // their rounded parameters alone cannot establish the affine section.
    Expansion difference{0};
    accumulate_product(difference, fractions[0].lower_weight, fractions[1].upper_weight, 1, work);
    accumulate_product(difference, fractions[1].lower_weight, fractions[0].upper_weight, -1, work);
    if (difference.back() != 0) {
      return {};
    }
    Surface fence;
    fence.origin = rim.origin;
    fence.u = rim.u;
    fence.v[root.projection_axis] = 1;
    const auto fence_height = exact_plane_height(fence, visit);
    const auto first = fence_height(ends[0]), last = fence_height(ends[1]);
    if (!first.back() || !last.back() || (first.back() > 0) == (last.back() > 0)) {
      return {};
    }
    const auto crossing = affine_section_crossing(ends, first, last, work);
    const auto parameter = rounded_affine_parameter(
        crossing.fraction, chart.min[along], chart.max[along]);
    if (!parameter || parameter->parameter != uv[along] ||
        parameter->lower == parameter->upper)
    {
      return {};
    }
    return interior_line_spline_contact(rim, trim, crossing.point, tolerance, visit);
  };
  auto contact = prove();
  remaining = work.predicates;
  return contact;
}

void detail::recover_saved_spline_rims(const Model &source,
                                      const Face &planar_face,
                                      const Surface &cutter,
                                      const BoundaryPlaneOptions &options,
                                      BoundaryPlaneIntersections &boundary,
                                      std::set<Id> &mapped_rims,
                                      size_t &junction_visits)
{
  if (boundary.events.size() < 2 || boundary.spline_visits >= options.max_spline_visits ||
      boundary.spline_coefficient_updates >= options.max_spline_coefficient_updates ||
      junction_visits >= options.max_junction_visits)
  {
    return;
  }
  ClipWork work{options.max_spline_visits - boundary.spline_visits,
                options.max_spline_coefficient_updates - boundary.spline_coefficient_updates,
                options.max_junction_visits - junction_visits};
  std::set<Id> anchors;
  for (const IntersectionEvent &event : boundary.events) {
    work.visit();
    if (event.vertex) {
      anchors.insert(event.vertex);
    }
  }
  if (anchors.size() >= 2) {
    const IdIndex<Edge> edges(source.edges);
    const IdIndex<Curve> curves(source.curves);
    for (BoundaryPlaneEdge &border : boundary.edges) {
      work.visit();
      const Edge &edge = *edges.at(border.edge);
      if (border.intersection.state != EdgePlaneState::Separated ||
          !anchors.contains(edge.vertices[0]) || !anchors.contains(edge.vertices[1]))
      {
        continue;
      }
      if (certify_saved_spline_rim(source, planar_face, edge, *curves.at(edge.curve), cutter,
                                   nullptr, options.tolerance.distance, work))
      {
        border.intersection.state = EdgePlaneState::Coincident;
        boundary.coincident_edges.push_back(edge.id);
        mapped_rims.insert(edge.id);
      }
    }
  }
  boundary.spline_visits = options.max_spline_visits - work.visits;
  boundary.spline_coefficient_updates = options.max_spline_coefficient_updates - work.coefficients;
  junction_visits = options.max_junction_visits - work.predicates;
}

namespace {
std::optional<SurfaceUV> inverse_plane_chart(const Surface &plane,
                                             PlaneProjection projection,
                                             Vec3 point,
                                             ClipWork &work)
{
  using detail::exact::product_sum;
  const int x = projection.axis(0), y = projection.axis(1);
  work.visit();
  const auto determinant = product_sum({{plane.u[x], plane.v[y]}, {-plane.u[y], plane.v[x]}});
  const auto u = product_sum({{point[x], plane.v[y]}, {-plane.origin[x], plane.v[y]},
                              {-point[y], plane.v[x]}, {plane.origin[y], plane.v[x]}});
  const auto v = product_sum({{plane.u[x], point[y]}, {-plane.u[x], plane.origin[y]},
                              {-plane.u[y], point[x]}, {plane.u[y], plane.origin[x]}});
  if (!determinant || !u || !v) {
    return {};
  }
  const auto cu = detail::exact::rounded_ratio(*u, *determinant);
  const auto cv = detail::exact::rounded_ratio(*v, *determinant);
  return cu && cv ? std::optional(SurfaceUV{*cu, *cv}) : std::nullopt;
}

std::optional<SurfaceDomain> enclose_plane_chart(const Surface &plane,
                                                PlaneProjection projection,
                                                const SurfaceBounds &bounds,
                                                ClipWork &work)
{
  SurfaceDomain result{{INFINITY, INFINITY}, {-INFINITY, -INFINITY}};
  const int x = projection.axis(0), y = projection.axis(1);
  for (double a : {bounds.min[x], bounds.max[x]}) {
    for (double b : {bounds.min[y], bounds.max[y]}) {
      Vec3 point;
      point[x] = a;
      point[y] = b;
      const auto uv = inverse_plane_chart(plane, projection, point, work);
      if (!uv) {
        return {};
      }
      for (int axis = 0; axis < 2; ++axis) {
        result.min[axis] = std::min(result.min[axis], std::nextafter((*uv)[axis], -INFINITY));
        result.max[axis] = std::max(result.max[axis], std::nextafter((*uv)[axis], INFINITY));
      }
    }
  }
  return result;
}

std::optional<SurfaceDomain> expand_spline_trim_chart(const Face &face,
                                                      const FaceTrim &trim,
                                                      const SurfaceDomain &chart,
                                                      ClipWork &work)
{
  const auto bounds = bound_trim_outline(std::span(trim.borders).first(face.outer.size()), work, true);
  if (!bounds) {
    return {};
  }
  SurfaceDomain result;
  for (int axis = 0; axis < 2; ++axis) {
    const double low = bounds->min[axis], high = bounds->max[axis];
    const double padding = (high - low) / 40;
    result.min[axis] = std::max(chart.min[axis], std::nextafter(low - padding, -INFINITY));
    result.max[axis] = std::min(chart.max[axis], std::nextafter(high + padding, INFINITY));
  }
  return result;
}

bool prove_matching_trim_roots(const TrimBorder &border,
                               const Surface &owner,
                               const SurfacePatch &target,
                               const std::array<double, 2> &parameter_bound,
                               const SurfaceDomain &chart_bound,
                               size_t &work,
                               const Curve *owner_profile = nullptr,
                               const Surface *boundary_plane = nullptr,
                               SurfaceDomain *proved_target = nullptr);

/** Two transverse trim contacts and an interior material sample identify the retained
 * span of the original isocurve without searching the rest of either surface chart. */
std::optional<detail::RegularSurfaceCuts> fit_clipped_isoline(
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<const FaceTrim *, 2> &trims,
    const SurfaceDomain &chart,
    const SplinePlaneIsoline &isoline,
    std::span<const detail::RegularTrimContact> contacts,
    double tolerance,
    size_t &fitting_work,
    ClipWork &work)
{
  const auto &spline = *supports[1]->spline;
  const int along = 1 - isoline.fixed_axis;
  const int degree = along ? spline.v_degree : spline.u_degree;
  const size_t count = along ? spline.v_count : spline.u_count;
  const bool affine = degree == 1 && count == 2;
  const auto sweep = !affine && along == 0 ? detail::axis_aligned_spline_sweep(*supports[1]) :
                                            std::nullopt;
  const bool constant_sweep_coordinate = sweep && supports[0]->u[sweep->world_axis] == 0 &&
                                         supports[0]->v[sweep->world_axis] == 0;
  if (isoline.root.tangent || contacts.size() != 2 || (!affine && !constant_sweep_coordinate)) {
    return {};
  }
  // Equal weights on the two rows give a common denominator along the
  // varying axis. Its degree-one isocurve is affine even at the exact root
  // inside a rounded fixed-parameter bracket.
  if (affine) {
    const size_t width = along ? spline.u_count : spline.v_count;
    const size_t stride = along ? spline.u_count : 1;
    for (size_t i = 0; i < width; ++i) {
      work.visit();
      const size_t pole = along ? i : i * spline.u_count;
      if (spline.weights[pole] != spline.weights[pole + stride]) {
        return {};
      }
    }
  }
  const int fixed = isoline.fixed_axis;
  for (const auto &contact : contacts) {
    const auto &bounds = contact.enclosure[1];
    if (bounds.max[fixed] < isoline.root.lower || isoline.root.upper < bounds.min[fixed]) {
      return {};
    }
  }
  const detail::RegularTrimContact *first = &contacts[0], *last = &contacts[1];
  if (first->maps[1][along] > last->maps[1][along]) {
    std::swap(first, last);
  }
  const double low = first->enclosure[1].max[along], high = last->enclosure[1].min[along];
  const double middle = std::midpoint(low, high);
  if (!(low < middle && middle < high)) {
    return {};
  }
  auto sample = spline_root_strip(isoline, chart);
  sample.min[along] = std::nextafter(middle, -INFINITY);
  sample.max[along] = std::nextafter(middle, INFINITY);
  work.visit(spline.poles.size());
  const auto world = bound_surface(spline, sample);
  if (!world) {
    return {};
  }
  const auto inside = [&](const FaceTrim &trim, SurfaceUV lower, SurfaceUV upper) {
    const auto where = trim.classifier.classify_enclosure(lower, upper, work.predicates);
    work.visit(where.visited);
    return where.status == UVArrangementStatus::Success && where.inside;
  };
  const Vec3 lower = trims[0]->projection->project(world->min);
  const Vec3 upper = trims[0]->projection->project(world->max);
  if (!inside(*trims[0], {lower.x, lower.y}, {upper.x, upper.y}) ||
      !inside(*trims[1], sample.min, sample.max))
  {
    return {};
  }
  const double start = affine ? 0 : first->maps[1][along];
  const double end = affine ? 1 : last->maps[1][along];
  std::optional<Curve> carrier;
  if (affine) {
    carrier = bspline_curve({1, {start, start, end, end},
                             {first->event.position, last->event.position}, {1, 1}});
  }
  else {
    if (first->exact_line_contact_side || last->exact_line_contact_side ||
        !(chart.min[along] <= start && start < end && end <= chart.max[along]))
    {
      return {};
    }
    // The sweep changes one world coordinate linearly. The cutting plane fixes that
    // coordinate, so the section keeps the original rational profile and its parameter.
    RationalBSplineCurve section{degree, spline.u_knots,
                                 {spline.poles.begin(), spline.poles.begin() + count},
                                 {spline.weights.begin(), spline.weights.begin() + count}};
    for (Vec3 &pole : section.poles) {
      work.visit();
      pole[sweep->world_axis] = supports[0]->origin[sweep->world_axis];
    }
    carrier = bspline_curve(std::move(section));
  }
  if (!carrier) {
    return {};
  }
  IntersectionCurve cut{1, *carrier, start, end, 1, 2, {}};
  const Edge interval{0, 0, {}, start, end};
  for (int side = 0; side < 2; ++side) {
    const auto uv = [&](const detail::RegularTrimContact &contact) {
      return Vec3{contact.maps[side][0], contact.maps[side][1], 0};
    };
    const Vec3 a = uv(*first), b = uv(*last);
    std::optional<Curve> map;
    if (side == 0 && !affine) {
      map = planar_parameter_curve(*carrier, interval, *supports[side], tolerance);
    }
    else if (side == 1 && affine) {
      map = line(a, b);
    }
    else {
      map = bspline_curve({1, {start, start, end, end}, {a, b}, {1, 1}});
    }
    if (!map || !fitting_work) {
      return {};
    }
    const auto proof = check_parameter_curve(
        cut.curve, *map, *supports[side], interval, tolerance, nullptr, nullptr, fitting_work);
    fitting_work -= std::min(fitting_work, std::max<size_t>(1, proof.visited));
    if (proof.status != ParameterCurveStatus::Verified) {
      return {};
    }
    cut.uses.push_back({faces[side]->id, false, std::make_shared<const Curve>(*map), tolerance});
  }
  detail::RegularSurfaceCuts result;
  for (const auto *contact : {first, last}) {
    auto event = contact->event;
    event.id = result.events.size() + 1;
    if (contact->exact_line_contact_side) {
      const int side = *contact->exact_line_contact_side;
      const auto uv = contact->maps[side];
      event.attachments.front().rounded_line_spline = RoundedLineSplinePoint{
          cut.curve.spline, double(event.id - 1), supports[side]->id, {uv[0], uv[1], 0}};
    }
    result.events.push_back(std::move(event));
  }
  result.cuts.push_back(std::move(cut));
  result.segments = 1;
  return result;
}

std::optional<detail::RegularSurfaceCuts> fit_translated_section_from_contacts(
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<const FaceTrim *, 2> &trims,
    const SurfaceDomain &chart,
    const std::span<const detail::RegularTrimContact> contacts,
    double tolerance,
    size_t &fitting_work,
    ClipWork &work)
{
  if (contacts.size() != 2 ||
      std::any_of(contacts.begin(), contacts.end(), [](const auto &contact) {
        return contact.exact_line_contact_side.has_value();
      }))
  {
    return {};
  }
  // The exact projected controls need not have a Cartesian double exactly on
  // an oblique plane. Keep their rounded values and verify both face maps
  // over the complete restricted curve before accepting the section.
  auto section = translated_ruling_section(*supports[1]->spline, chart, *supports[0], 0,
                                            tolerance, work, true, true);
  if (!section) {
    section = translated_ruling_section(*supports[1]->spline, chart, *supports[0], 1,
                                       tolerance, work, true, true);
  }
  if (!section) {
    section = axial_ruling_section(*supports[1], *supports[0], work);
  }
  if (!section) {
    return {};
  }
  const int along = section->along;
  const auto *first = &contacts.front(), *last = &contacts.back();
  if (first->maps[1][along] > last->maps[1][along]) {
    std::swap(first, last);
  }
  const double start = first->maps[1][along], end = last->maps[1][along];
  const double low = first->enclosure[1].max[along], high = last->enclosure[1].min[along];
  const double middle = std::midpoint(low, high);
  if (!(chart.min[along] <= start && start < end && end <= chart.max[along] &&
        low < middle && middle < high))
  {
    return {};
  }
  const auto &basis = *section->spatial.spline;
  const auto chart_sample = rounded_homogeneous_point(
      restrict_section_controls(
          *section->map.spline, section->chart_controls, middle, middle, work).front(), work);
  const auto world_sample = rounded_homogeneous_point(
      restrict_section_controls(basis, section->world_controls, middle, middle, work).front(), work);
  if (!chart_sample || !world_sample) {
    return {};
  }
  const auto inside = [&](const FaceTrim &trim, const Vec3 point) {
    SurfaceUV lower, upper;
    for (int axis = 0; axis < 2; ++axis) {
      lower[axis] = std::nextafter(point[axis], -INFINITY);
      upper[axis] = std::nextafter(point[axis], INFINITY);
    }
    const auto where = trim.classifier.classify_enclosure(lower, upper, work.predicates);
    work.visit(where.visited);
    return where.status == UVArrangementStatus::Success && where.inside;
  };
  if (!inside(*trims[1], *chart_sample) ||
      !inside(*trims[0], trims[0]->projection->project(*world_sample)))
  {
    return {};
  }
  if (!curve_interval_near_vertex(
          section->spatial, start, start, first->event.position, tolerance / 4, work) ||
      !curve_interval_near_vertex(
          section->spatial, end, end, last->event.position, tolerance / 4, work))
  {
    return {};
  }
  const Edge interval{0, 0, {}, start, end};
  // Both roots already name native graph vertices. Restrict the section to their
  // span and retain those exact endpoints in each represented curve.
  const auto anchored = refit_planar_section_span(
      section->spatial, interval, *supports[0], first->event.position, last->event.position,
      tolerance, work, true);
  Surface uv_plane;
  uv_plane.u = {1, 0, 0};
  uv_plane.v = {0, 1, 0};
  const auto chart_point = [](const detail::RegularTrimContact &contact) {
    return Vec3{contact.maps[1][0], contact.maps[1][1], 0};
  };
  const auto mapped = refit_planar_section_span(
      section->map, interval, uv_plane, chart_point(*first), chart_point(*last), tolerance, work, true);
  if (!anchored || !mapped) {
    return {};
  }
  section->spatial = *anchored;
  section->map = *mapped;
  if (!fitting_work) {
    return {};
  }
  const auto proof = check_parameter_curve(
      section->spatial, section->map, *supports[1], interval, tolerance, nullptr, nullptr, fitting_work);
  fitting_work -= std::min(fitting_work, std::max<size_t>(1, proof.visited));
  if (proof.status != ParameterCurveStatus::Verified) {
    return {};
  }
  const auto plane_map = planar_parameter_curve(section->spatial, interval, *supports[0], tolerance);
  if (!plane_map) {
    return {};
  }
  detail::RegularSurfaceCuts result;
  for (const auto *contact : {first, last}) {
    auto event = contact->event;
    event.id = result.events.size() + 1;
    result.events.push_back(std::move(event));
  }
  result.cuts.push_back({1, section->spatial, start, end, 1, 2,
                         {{faces[0]->id, false, std::make_shared<const Curve>(*plane_map), tolerance},
                          {faces[1]->id, false, std::make_shared<const Curve>(section->map), tolerance}}});
  result.segments = 1;
  return result;
}

struct SharedSplinePlaneContact {
  double parameter;
  Vec3 position;
  Vec3 junction;
  SurfaceDomain chart;
};

/** A fit with a relocated endpoint must retain the topology of the traced cut.
 * Prove that its published map only meets the original trims at attachments. */
bool relocated_section_clears_rim(const Model &source,
                                  Id owner,
                                  const FaceTrim &trim,
                                  const detail::RegularSurfaceCuts &section,
                                  size_t &work)
{
  const IdIndex<IntersectionEvent> events(section.events);
  for (const IntersectionCurve &cut : section.cuts) {
    const auto use = std::ranges::find(cut.uses, owner, &IntersectionCurveUse::face);
    if (use == cut.uses.end() || !use->parameter_curve || use->source_boundary) {
      return false;
    }
    const std::array ends{events.at(cut.first_event), events.at(cut.last_event)};
    Edge section_edge{0, 0, {}, cut.start, cut.end};
    for (int end = 0; end < 2; ++end) {
      if (!ends[end] || ends[end]->id > std::numeric_limits<Id>::max() - source.next_id) {
        return false;
      }
      section_edge.vertices[end] = ends[end]->vertex ? ends[end]->vertex :
                                                      source.next_id + ends[end]->id;
    }
    for (const TrimBorder &border : trim.borders) {
      if (!work) {
        return false;
      }
      --work;
      const auto [lo, hi] = std::minmax(border.edge.start, border.edge.end);
      const bool reversed = border.edge.end < border.edge.start;
      std::vector<std::pair<double, Id>> splits{{lo, border.edge.vertices[reversed]},
                                                {hi, border.edge.vertices[!reversed]}};
      for (int end = 0; end < 2; ++end) {
        for (const auto &attachment : ends[end]->attachments) {
          if (attachment.edge == border.edge.id && lo < attachment.parameter &&
              attachment.parameter < hi)
          {
            splits.emplace_back(attachment.parameter, section_edge.vertices[end]);
          }
        }
      }
      std::sort(splits.begin(), splits.end());
      for (size_t i = 1; i < splits.size(); ++i) {
        const auto [a, va] = splits[i - 1];
        const auto [b, vb] = splits[i];
        if (a == b || !detail::fitted_uv_interiors_separate(
                          *use->parameter_curve, section_edge,
                          border.map, Edge{0, 0, {va, vb}, a, b}, work,
                          /*compare_monotone_graphs=*/true))
        {
          return false;
        }
      }
    }
  }
  return true;
}

/** Fitted rims and their two chart lifts can cross a grazing plane at
 * different edge parameters. Recover the common junction on the original
 * supports, then attach it to one parameter of the existing spatial rim. */
std::optional<SharedSplinePlaneContact> shared_spline_plane_contact(
    const Model &source,
    const Face &owner,
    const TrimBorder &border,
    const Surface &plane,
    const IntersectionEvent &event,
    const std::array<double, 2> &lifted,
    const BoundaryPlaneOptions &options,
    BoundaryPlaneIntersections &native,
    ClipWork &work)
{
  const auto &attachment = event.attachments.front();
  const auto &witness = attachment.rounded_spline_root;
  if (!witness || witness->plane != plane.id || border.spatial.kind != CurveKind::BSpline ||
      !border.spatial.spline || border.map.kind != CurveKind::BSpline)
  {
    return {};
  }
  const double t = attachment.parameter;
  const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
  const auto &spline = *border.spatial.spline;
  const auto next_knot = std::upper_bound(spline.knots.begin(), spline.knots.end(), t);
  if (next_knot == spline.knots.begin() || next_knot == spline.knots.end()) {
    return {};
  }
  const std::array span{std::max(low, *(next_knot - 1)), std::min(high, *next_knot)};
  if (!(span[0] < std::min(witness->lower, lifted[0]) &&
        std::max(witness->upper, lifted[1]) < span[1]))
  {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  const SplinePlaneRoot root{t, witness->lower, witness->upper, false};
  const auto stored = witness->canonical_affine ?
                          detail::canonical_affine_spline_plane_root(
                              border.spatial, plane, root, tolerance, work.predicates) :
                          detail::represented_spline_plane_root(border.spatial, plane, root, tolerance);
  if (stored != event.position ||
      !curve_interval_near_vertex(border.spatial, root.lower, root.upper, event.position,
                                  tolerance, work))
  {
    return {};
  }

  struct RimUse {
    const Face *face;
    const Coedge *edge;
  };
  std::array<RimUse, 2> uses;
  size_t count = 0;
  for (const Face &face : source.faces) {
    const auto collect = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        work.visit();
        if (use.edge != border.edge.id) {
          continue;
        }
        if (count == uses.size()) {
          return false;
        }
        uses[count++] = {&face, &use};
      }
      return true;
    };
    if (!collect(face.outer) || !std::ranges::all_of(face.holes, collect)) {
      return {};
    }
  }
  if (count != uses.size() || uses[0].face == uses[1].face) {
    return {};
  }
  if (uses[1].face->id < uses[0].face->id) {
    std::swap(uses[0], uses[1]);
  }
  const int side = uses[0].face->id == owner.id ? 0 : 1;
  if (uses[side].face->id != owner.id) {
    return {};
  }
  const std::array supports{surface(source, uses[0].face->surface),
                            surface(source, uses[1].face->surface)};
  if (!supports[0] || !supports[1] || supports[0] == supports[1]) {
    return {};
  }

  const auto sample = evaluate_spline(spline, t);
  if (!sample) {
    return {};
  }
  int axis = 0;
  for (int i = 1; i < 3; ++i) {
    if (std::abs(sample->derivative[i]) > std::abs(sample->derivative[axis])) {
      axis = i;
    }
  }
  const double speed = std::abs(sample->derivative[axis]);
  if (!(speed > 0)) {
    return {};
  }
  const double reach = 32 * tolerance / speed;
  const Edge band{0, 0, {}, std::max(span[0], t - reach), std::min(span[1], t + reach)};
  if (!(band.start < t && t < band.end)) {
    return {};
  }
  std::array<SurfaceDomain, 2> domains;
  std::array<SurfaceUV, 2> seeds;
  for (int i = 0; i < 2; ++i) {
    const auto &map = uses[i].edge->parameter_curve;
    const Surface &support = *supports[i];
    if (!map || map->kind != CurveKind::BSpline || !map->spline ||
        support.kind != SurfaceKind::BSpline || !support.spline ||
        !detail::prove_shared_spline_plane_crossing(
            border.spatial, *map, support, plane, span, work.predicates))
    {
      return {};
    }
    const auto bounds = bound_trim_curve(*map, band.start, band.end, work);
    const auto domain = spline_domain(*support.spline);
    if (!bounds || !domain) {
      return {};
    }
    const Vec3 seed = evaluate(*map, t);
    for (int d = 0; d < 2; ++d) {
      const double padding = (bounds->max[d] - bounds->min[d]) / 8 +
                             256 * std::numeric_limits<double>::epsilon() *
                                 std::max(1., std::abs(seed[d]));
      seeds[i][d] = seed[d];
      domains[i].min[d] = std::max((*domain)[d].min, bounds->min[d] - padding);
      domains[i].max[d] = std::min((*domain)[d].max, bounds->max[d] + padding);
    }
  }
  const std::array patches{SurfacePatch{*supports[0], domains[0]},
                           SurfacePatch{*supports[1], domains[1]}};
  const auto junction = detail::locate_spline_plane_junction(
      patches, plane, seeds, tolerance / 64, work.predicates);
  if (!junction || native.spline_visits >= options.max_spline_visits ||
      native.spline_coefficient_updates >= options.max_spline_coefficient_updates)
  {
    return {};
  }

  // Use a transverse world coordinate of the proved contact to pick the
  // same parameter on the immutable rim for both owners. Publishing the
  // junction's world point directly would move the original carrier.
  Surface fence{0, SurfaceKind::Plane};
  fence.origin[axis] = junction->position[axis];
  fence.u[(axis + 1) % 3] = 1;
  fence.v[(axis + 2) % 3] = 1;
  const auto crossing = intersect_spline_plane(
      border.spatial, band, fence,
      {tolerance, options.max_spline_visits - native.spline_visits,
       options.max_spline_coefficient_updates - native.spline_coefficient_updates, true});
  native.spline_visits += crossing.visited;
  native.spline_coefficient_updates += crossing.coefficient_updates;
  if (crossing.status != SplinePlaneStatus::Complete || crossing.roots.size() != 1) {
    return {};
  }
  const auto &anchor = crossing.roots.front();
  const double allowance = std::min(
      {tolerance, uses[0].edge->parameter_tolerance, uses[1].edge->parameter_tolerance}) / 16;
  const double distance = (allowance - junction->radius) / 2;
  if (anchor.tangent || !(band.start < anchor.lower && anchor.upper < band.end) ||
      !(distance > 0))
  {
    return {};
  }
  const auto bounds = bound_trim_curve(border.spatial, anchor.lower, anchor.upper, work);
  if (!bounds || !bounds_near_vertex(*bounds, junction->position, distance)) {
    return {};
  }
  for (int i = 0; i < 2; ++i) {
    const auto uv = bound_trim_curve(
        *uses[i].edge->parameter_curve, anchor.parameter, anchor.parameter, work);
    if (!uv) {
      return {};
    }
    SurfaceDomain chart;
    for (int d = 0; d < 2; ++d) {
      chart.min[d] = std::nextafter(uv->min[d], -INFINITY);
      chart.max[d] = std::nextafter(uv->max[d], INFINITY);
    }
    work.visit(supports[i]->spline->poles.size());
    const auto point = bound_surface(*supports[i]->spline, chart);
    if (!point || !bounds_near_vertex(*point, junction->position, distance)) {
      return {};
    }
  }
  return SharedSplinePlaneContact{anchor.parameter,
                                  evaluate(border.spatial, anchor.parameter),
                                  junction->position,
                                  junction->enclosure[side]};
}

/** Bound the only possible contact of two spline arcs to their shared native
 * endpoint. Away from it their projections separate. In a small enclosure
 * of the endpoint, a second monotone projection rules out another crossing. */
bool spline_arcs_clear_at_shared_vertex(const Edge &first,
                                        const Curve &first_curve,
                                        const Edge &second,
                                        const Curve &second_curve,
                                        double tolerance,
                                        ClipWork &work,
                                        const auto &anchor_position)
{
  if (!first_curve.spline || !second_curve.spline) {
    return false;
  }
  const std::array curves{&first_curve, &second_curve};
  std::array<double, 2> start, end;
  Id shared = 0;
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < 2; ++j) {
      if (first.vertices[i] && first.vertices[i] == second.vertices[j]) {
        if (shared) {
          return false;
        }
        shared = first.vertices[i];
        start = {end_parameter(first, i), end_parameter(second, j)};
        end = {end_parameter(first, 1 - i), end_parameter(second, 1 - j)};
      }
    }
  }
  if (!shared) {
    return false;
  }

  std::array<Vec3, 2> rays;
  for (int i = 0; i < 2; ++i) {
    const Vec3 derivative = tangent(*curves[i], start[i]);
    const double speed = length(derivative);
    if (!(speed > 0) || !std::isfinite(speed)) {
      return false;
    }
    rays[i] = derivative * ((start[i] < end[i] ? 1. : -1.) / speed);
  }
  const Vec3 separation = rays[0] - rays[1];
  const Vec3 progress = rays[0] + rays[1];
  const auto compare = [&](const HomogeneousSplinePoint &a,
                           const HomogeneousSplinePoint &b,
                           Vec3 direction) {
    const auto project = [&](const HomogeneousSplinePoint &point) {
      Expansion projection{0};
      for (int axis = 0; axis < 3; ++axis) {
        work.visit();
        require(detail::exact::accumulate_scaled(projection, point[axis], direction[axis]),
                "Spline endpoint projection exceeded exact arithmetic");
      }
      return projection;
    };
    Expansion difference{0};
    accumulate_product(difference, project(b), a[3], 1, work);
    accumulate_product(difference, project(a), b[3], -1, work);
    return difference.back();
  };
  const auto increases = [&](int i, double limit, Vec3 direction) {
    const auto &spline = *curves[i]->spline;
    if (spline.degree > detail::max_exact_spline_degree) {
      return false;
    }
    if (start[i] > limit) {
      direction = direction * -1;
    }
    const auto [low, high] = std::minmax(start[i], limit);
    for (double left = low; left < high;) {
      const auto knot = std::upper_bound(spline.knots.begin(), spline.knots.end(), left);
      if (knot == spline.knots.end()) {
        return false;
      }
      const double right = std::min(high, *knot);
      const auto controls = homogeneous_bernstein_span(spline, left, right, work);
      for (int j = 0; j < spline.degree; ++j) {
        if (controls[j][3].back() <= 0 || controls[j + 1][3].back() <= 0 ||
            compare(controls[j], controls[j + 1], direction) <= 0)
        {
          return false;
        }
      }
      left = right;
    }
    return true;
  };
  if (!increases(0, end[0], separation) || !increases(1, end[1], separation * -1)) {
    return false;
  }
  const std::array starts{exact_spline_position(*first_curve.spline, start[0], work),
                          exact_spline_position(*second_curve.spline, start[1], work)};
  if (compare(starts[1], starts[0], separation) >= 0) {
    return true;
  }
  const Vec3 position = anchor_position(shared, start[0]);
  for (int i = 0; i < 2; ++i) {
    double limit = end[i];
    int subdivisions = 0;
    while (!curve_interval_near_vertex(*curves[i], start[i], limit, position, tolerance / 16, work)) {
      const double middle = std::midpoint(start[i], limit);
      if (start[i] == middle || limit == middle || subdivisions++ == 64) {
        return false;
      }
      limit = middle;
    }
    const Vec3 outward = separation * (i == 0 ? 1 : -1);
    if (compare(starts[1 - i], exact_spline_position(*curves[i]->spline, limit, work), outward) <= 0 ||
        !increases(i, limit, progress))
    {
      return false;
    }
  }
  return true;
}

struct SavedSplineCoedge {
  Id face;
  const Coedge *use;
};

std::optional<SavedSplineCoedge> find_adjacent_spline_coedge(const Model &source,
                                                            Id edge,
                                                            const Surface &receiving,
                                                            std::array<Id, 2> excluded,
                                                            ClipWork &work)
{
  std::optional<SavedSplineCoedge> neighbor;
  const auto find_use = [&](const std::vector<Coedge> &loop) -> const Coedge * {
    work.visit(loop.size());
    const auto use = std::ranges::find(loop, edge, &Coedge::edge);
    return use == loop.end() ? nullptr : &*use;
  };
  for (const Face &face : source.faces) {
    work.visit();
    if (face.id == excluded[0] || face.id == excluded[1]) {
      continue;
    }
    const Surface &owner = *surface(source, face.surface);
    if (owner.kind != SurfaceKind::BSpline) {
      continue;
    }
    const Coedge *use = find_use(face.outer);
    for (const auto &hole : face.holes) {
      if (!use) {
        use = find_use(hole);
      }
    }
    if (!use || !use->parameter_curve ||
        !detail::same_spline_chart_coefficients(receiving, owner, work.predicates))
    {
      continue;
    }
    if (neighbor) {
      return {};
    }
    neighbor = SavedSplineCoedge{face.id, use};
  }
  return neighbor;
}

/** Reuse the curve already on the spline boundary when it enters the
 * bounded plane at one of the plane's original vertices. */
std::optional<detail::SplinePlaneFaceCuts> collect_axial_rim_with_planar_endpoint(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    BoundaryPlaneOptions options,
    size_t edges_left,
    size_t &verification_left,
    ClipWork &work)
{
  Id candidate = 0;
  const auto shares = [&](const Edge &rim, const std::vector<Coedge> &loop) {
    return std::ranges::any_of(loop, [&](const Coedge &use) {
      work.visit();
      const auto &corners = edge(source, use.edge)->vertices;
      return std::find_first_of(rim.vertices.begin(), rim.vertices.end(),
                                corners.begin(), corners.end()) != rim.vertices.end();
    });
  };
  for (const Coedge &use : spline_face.outer) {
    work.visit();
    const Edge &rim = *edge(source, use.edge);
    const Curve &carrier = *curve(source, rim.curve);
    if (carrier.spline && use.parameter_curve && use.parameter_curve->spline &&
        (shares(rim, plane_face.outer) || std::ranges::any_of(plane_face.holes, [&](const auto &loop) {
           return shares(rim, loop);
         })) && spline_has_exact_plane_incidence(*carrier.spline, plane, work))
    {
      if (candidate) {
        return {};
      }
      candidate = use.edge;
    }
  }
  if (!candidate || !verification_left) {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  const auto section = axial_ruling_section(support, plane, work);
  if (!section) {
    return {};
  }
  const auto roof = prepare_trim(source, spline_face, support, &chart, edges_left, tolerance, work);
  const auto wall = prepare_trim(source, plane_face, plane, nullptr, edges_left, tolerance, work, true);
  if (std::ranges::find(wall.borders, candidate, [](const TrimBorder &b) { return b.edge.id; }) !=
      wall.borders.end())
  {
    return {};
  }
  const auto rim = std::ranges::find(
      roof.borders, candidate, [](const TrimBorder &border) { return border.edge.id; });
  if (rim == roof.borders.end() || !rim->map.spline) {
    return {};
  }
  const Edge &edge = rim->edge;
  const Curve &map = rim->map;
  const auto fit = check_parameter_curve(rim->spatial, map, support, edge, tolerance / 4,
                                         nullptr, nullptr, verification_left);
  verification_left -= std::min(verification_left, std::max(size_t(1), fit.visited));
  if (fit.status != ParameterCurveStatus::Verified) {
    return {};
  }
  const std::array uv{evaluate(map, edge.start), evaluate(map, edge.end)};
  const bool increasing = (uv[0].x < uv[1].x) == (edge.start < edge.end);
  work.visit(map.spline->poles.size());
  if (uv[0].x == uv[1].x ||
      !(increasing ? std::ranges::is_sorted(map.spline->poles, std::less{}, &Vec3::x) :
                     std::ranges::is_sorted(map.spline->poles, std::greater{}, &Vec3::x)))
  {
    return {};
  }
  options.max_spline_visits = work.visits;
  options.max_spline_coefficient_updates = work.coefficients;
  const auto boundary = intersect_face_boundaries_plane(source, std::span(&spline_face.id, 1),
                                                         plane, options);
  work.visits -= boundary.spline_visits;
  work.coefficients -= boundary.spline_coefficient_updates;
  if (boundary.status != BoundaryPlaneStatus::Resolved ||
      boundary.coincident_edges != std::vector<Id>{edge.id} ||
      !std::ranges::all_of(edge.vertices, [&](Id id) {
        return std::ranges::find(boundary.events, id, &IntersectionEvent::vertex) !=
               boundary.events.end();
      }))
  {
    return {};
  }
  const auto extent = bound_trim_outline(
      std::span(roof.borders).first(spline_face.outer.size()), work, true);
  if (!extent) {
    return {};
  }
  const std::array axes{wall.projection->axis(0), wall.projection->axis(1)};
  std::array<std::optional<int>, 2> caps;
  for (int end = 0; end < 2; ++end) {
    const Vertex &anchor = *vertex(source, edge.vertices[end]);
    const double start = uv[end].x;
    const bool incoming = start < uv[1 - end].x;
    const double far = incoming ? std::max(chart.min[0], extent->min.x) :
                                  std::min(chart.max[0], extent->max.x);
    if (!curve_interval_near_vertex(section->spatial, start, start, anchor.position, tolerance, work)) {
      return {};
    }
    if (curve_interval_near_vertex(section->spatial, start, far, anchor.position, tolerance, work) ||
        axial_tail_misses_spline_trim(
            *section, boundary, roof, edge, anchor, axes, start, far, tolerance, work)) {
      continue;
    }
    caps[end] = axial_tail_planar_cap_axis(
        section->spatial, wall, chart, start, anchor, incoming, tolerance, work);
    if (!caps[end]) {
      return {};
    }
  }
  if (!std::ranges::all_of(boundary.events, [&](const IntersectionEvent &event) {
        work.visit();
        if (event.vertex == edge.vertices[0] || event.vertex == edge.vertices[1]) {
          return true;
        }
        for (int end = 0; end < 2; ++end) {
          if (caps[end]) {
            const int axis = *caps[end];
            const double cap = vertex(source, edge.vertices[end])->position[axis];
            const double opposite = vertex(source, edge.vertices[1 - end])->position[axis];
            const int side = cap < opposite ? 1 : -1;
            if (side * ((long double)event.position[axis] - cap) < -tolerance) {
              return true;
            }
          }
        }
        return false;
      }))
  {
    return {};
  }

  const detail::PlanarProjection projection{axes[0], axes[1]};
  size_t visits = 0;
  Curve projected;
  const bool exact = detail::project_planar_arc(
      rim->spatial, plane, projection, projected, visits, work.predicates);
  work.visit(visits);
  if (!exact || !std::ranges::all_of(wall.borders, [&](const TrimBorder &border) {
        work.visit();
        return detail::fitted_uv_interiors_separate(
                   projected, edge, border.map, border.edge, work.predicates, true) ||
               spline_arcs_clear_at_shared_vertex(
                   edge, rim->spatial, border.edge, border.spatial, tolerance, work,
                   [&](Id id, double) { return vertex(source, id)->position; });
      }))
  {
    return {};
  }
  const Vec3 middle = evaluate(projected, std::midpoint(edge.start, edge.end));
  const auto location = wall.classifier.classify({middle.x, middle.y}, uv_tolerance,
                                                   work.predicates);
  work.visit(location.visited);
  if (location.status != UVArrangementStatus::Success || !location.inside) {
    return {};
  }
  const auto plane_map = planar_parameter_curve(rim->spatial, edge, plane, tolerance / 4);
  if (!plane_map) {
    return {};
  }
  detail::SplinePlaneFaceCuts result;
  for (int end = 0; end < 2; ++end) {
    const Id id = edge.vertices[end];
    result.events.push_back({Id(end + 1), vertex(source, id)->position,
                             {{edge.id, end_parameter(edge, end)}}, id});
  }
  result.cuts.push_back({1, rim->spatial, edge.start, edge.end, 1, 2,
                         {{spline_face.id, rim->original->reversed, rim->original->parameter_curve,
                           tolerance, true},
                          {plane_face.id, false, std::make_shared<const Curve>(*plane_map), tolerance}},
                         edge.id});
  return result;
}

/** The two straight sides of a triangular plane trim can bound the same
 * curved cut that a previous operation stored on an identical spline chart. */
std::optional<detail::SplinePlaneFaceCuts> collect_axial_rim_in_planar_triangle(
    const Model &source,
    const Face &spline_face,
    const Surface &support,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    int axis,
    size_t edges_left,
    size_t &verification_left,
    double tolerance,
    ClipWork &work)
{
  const auto section = axial_ruling_section(support, plane, work);
  if (!section || !verification_left) {
    return {};
  }
  const auto wall = prepare_trim(source, plane_face, plane, nullptr, edges_left, tolerance, work);
  const auto roof = prepare_trim(source, spline_face, support, &chart, edges_left, tolerance, work);
  const std::array projection{(axis + 1) % 3, (axis + 2) % 3};
  const Edge full_section{0, 0, {}, chart.min[0], chart.max[0]};
  const auto crossing = [&](int coordinate, double value) -> std::optional<SplinePlaneRoot> {
    if (!work.visits || !work.coefficients) {
      return {};
    }
    Surface fence;
    fence.origin[coordinate] = value;
    fence.u[(coordinate + 1) % 3] = 1;
    fence.v[(coordinate + 2) % 3] = 1;
    const auto hits = detail::intersect_spline_plane_with_work(
        section->spatial, full_section, fence, {tolerance, work.visits, work.coefficients, true},
        &work.predicates);
    work.visits -= hits.visited;
    work.coefficients -= hits.coefficient_updates;
    if (hits.status != SplinePlaneStatus::Complete || hits.roots.size() != 1 ||
        hits.roots.front().tangent)
    {
      return {};
    }
    return hits.roots.front();
  };
  for (const TrimBorder &rim : wall.borders) {
    work.visit();
    if (!rim.spatial.spline || !rim.original->parameter_curve) {
      continue;
    }
    const Edge &edge = rim.edge;
    const auto adjacent = find_adjacent_spline_coedge(
        source, edge.id, support, {spline_face.id, plane_face.id}, work);
    if (!adjacent) {
      continue;
    }
    const Curve &map = *adjacent->use->parameter_curve;
    if (!map.spline || !detail::spline_trim_in_chart(map, edge, chart) || !verification_left) {
      continue;
    }
    const auto verified = check_parameter_curve(
        rim.spatial, map, support, edge, tolerance / 4, nullptr, nullptr, verification_left);
    verification_left -= std::min(verification_left, std::max(size_t(1), verified.visited));
    if (verified.status != ParameterCurveStatus::Verified) {
      continue;
    }
    const std::array u{evaluate(map, edge.start).x, evaluate(map, edge.end).x};
    const bool increasing = (u[0] < u[1]) == (edge.start < edge.end);
    const auto &poles = map.spline->poles;
    work.visit(poles.size());
    if (u[0] == u[1] || !(increasing ? std::ranges::is_sorted(poles, std::less{}, &Vec3::x) :
                                     std::ranges::is_sorted(poles, std::greater{}, &Vec3::x)))
    {
      continue;
    }
    const std::array points{vertex(source, edge.vertices[0])->position,
                            vertex(source, edge.vertices[1])->position};
    std::array<const TrimBorder *, 2> sides{};
    bool triangle = true;
    for (const TrimBorder &border : wall.borders) {
      if (border.edge.id == edge.id) {
        continue;
      }
      const std::array incident{
          std::ranges::find(border.edge.vertices, edge.vertices[0]) != border.edge.vertices.end(),
          std::ranges::find(border.edge.vertices, edge.vertices[1]) != border.edge.vertices.end()};
      if (border.spatial.kind != CurveKind::Line || incident[0] == incident[1] ||
          sides[incident[1]])
      {
        triangle = false;
        break;
      }
      sides[incident[1]] = &border;
    }
    if (!triangle || !sides[0] || !sides[1]) {
      continue;
    }
    for (const int coordinate : projection) {
      const auto [minimum, maximum] = std::minmax({points[0][coordinate], points[1][coordinate]});
      if (!(minimum < maximum) || !std::ranges::all_of(wall.borders, [&](const TrimBorder &border) {
            return axial_wall_border_within(border, coordinate, minimum, 1, work) &&
                   axial_wall_border_within(border, coordinate, maximum, -1, work);
          }))
      {
        continue;
      }
      std::array u_range{std::min(u[0], u[1]), std::max(u[0], u[1])};
      bool anchored = true;
      for (int end = 0; end < 2; ++end) {
        const Curve &line = sides[end]->spatial;
        const int fence = line.u[projection[0]] == 0 ? projection[0] : projection[1];
        if (line.u[fence] != 0 || line.origin[fence] != points[end][fence] ||
            evaluate(section->spatial, u[end]) != points[end])
        {
          anchored = false;
          break;
        }
        const auto matches = [&](const std::optional<SplinePlaneRoot> &root) {
          if (!root) {
            return false;
          }
          const double first = std::min(u[end], root->lower), last = std::max(u[end], root->upper);
          u_range[0] = std::min(u_range[0], first);
          u_range[1] = std::max(u_range[1], last);
          return curve_interval_near_vertex(section->spatial, first, last, points[end],
                                            tolerance, work);
        };
        if (!matches(crossing(coordinate, points[end][coordinate])) ||
            (coordinate != fence && !matches(crossing(fence, points[end][fence]))))
        {
          anchored = false;
          break;
        }
      }
      if (!anchored) {
        continue;
      }
      const auto map_bounds = bound_trim_curve(map, edge.start, edge.end, work);
      if (!map_bounds) {
        continue;
      }
      SurfaceUV low{map_bounds->min.x, map_bounds->min.y};
      SurfaceUV high{map_bounds->max.x, map_bounds->max.y};
      for (const auto &point : restrict_section_controls(*section->map.spline,
                   section->chart_controls, u_range[0], u_range[1], work))
      {
        const auto uv = rounded_homogeneous_point(point, work);
        if (!uv || point[3].back() <= 0) {
          anchored = false;
          break;
        }
        for (int i = 0; i < 2; ++i) {
          low[i] = std::min(low[i], std::nextafter((*uv)[i], -INFINITY));
          high[i] = std::max(high[i], std::nextafter((*uv)[i], INFINITY));
        }
      }
      if (!anchored) {
        continue;
      }
      const auto inside = roof.classifier.classify_rectangle(low, high, uv_tolerance, work.predicates);
      work.visit(inside.visited);
      if (inside.status != UVArrangementStatus::Success || !inside.inside) {
        continue;
      }
      detail::SplinePlaneFaceCuts result;
      for (int end = 0; end < 2; ++end) {
        result.events.push_back({Id(end + 1), points[end], {{edge.id, end_parameter(edge, end)}},
                                 edge.vertices[end]});
      }
      result.cuts.push_back({1, rim.spatial, edge.start, edge.end, 1, 2,
                             {{plane_face.id, rim.original->reversed, rim.original->parameter_curve,
                               tolerance, true},
                              {adjacent->face, adjacent->use->reversed, adjacent->use->parameter_curve,
                               tolerance, true},
                              {spline_face.id, false, adjacent->use->parameter_curve, tolerance}},
                             edge.id});
      return result;
    }
  }
  return {};
}

/** A planar rim can retain the section from an earlier split of the same
 * spline support. Reuse it when the two uncovered tails miss the finite
 * plane and the retained rim lies inside the receiving spline trim. */
std::optional<detail::SplinePlaneFaceCuts> collect_saved_axial_plane_rim(
    const Model &source,
    const Face &spline_face,
    const Surface &spline,
    const FaceTrim &roof,
    const Face &plane_face,
    const Surface &plane,
    const FaceTrim &wall,
    std::span<const detail::RegularTrimContact> contacts,
    double tolerance,
    ClipWork &work)
{
  if (contacts.size() != 2 ||
      !std::ranges::all_of(contacts, &detail::RegularTrimContact::toggles_overlap))
  {
    return {};
  }
  const auto section = axial_ruling_section(spline, plane, work);
  if (!section) {
    return {};
  }
  work.visit(wall.borders.size());
  if (std::ranges::any_of(wall.borders, &TrimBorder::rounded_plane_projection)) {
    return {};
  }
  const detail::PlanarProjection axes{wall.projection->axis(0), wall.projection->axis(1)};
  Curve projection;
  size_t projected = 0;
  const bool exact = detail::project_planar_arc(
      section->spatial, plane, axes, projection, projected, work.predicates);
  work.visit(projected);
  if (!exact) {
    return {};
  }
  struct Endpoint {
    double u;
    Id vertex;
    Vec3 position;
  };
  const auto contact_tip = [](const detail::RegularTrimContact &contact) {
    return Endpoint{contact.maps[1][0], contact.event.vertex, contact.event.position};
  };
  std::array tips{contact_tip(contacts[0]), contact_tip(contacts[1])};
  std::ranges::sort(tips, {}, &Endpoint::u);
  if (!(tips[0].u < tips[1].u)) {
    return {};
  }

  for (const TrimBorder &rim : wall.borders) {
    work.visit();
    if (!rim.spatial.spline || !spline_has_exact_plane_incidence(*rim.spatial.spline, plane, work)) {
      continue;
    }
    const auto neighbor = find_adjacent_spline_coedge(
        source, rim.edge.id, spline, {plane_face.id, spline_face.id}, work);
    if (!neighbor) {
      continue;
    }

    const Curve &map = *neighbor->use->parameter_curve;
    // The verified lift stays beside the exact section because each ruling
    // is normal to the plane. The section has just one world point per U.
    const auto correspondence = check_parameter_curve(
        rim.spatial, map, spline, rim.edge, tolerance / 4, nullptr, nullptr,
        std::min(size_t(8192), work.predicates));
    work.visit(correspondence.visited);
    if (correspondence.status != ParameterCurveStatus::Verified) {
      continue;
    }
    std::array<Endpoint, 2> ends;
    for (int end = 0; end < 2; ++end) {
      const Id id = rim.edge.vertices[end];
      ends[end] = {evaluate(map, end_parameter(rim.edge, end)).x, id, vertex(source, id)->position};
    }
    const bool reversed = ends[0].u > ends[1].u;
    if (reversed) {
      std::swap(ends[0], ends[1]);
    }
    if (!(tips[0].u <= ends[0].u && ends[0].u < ends[1].u && ends[1].u <= tips[1].u) ||
        (tips[0].u == ends[0].u && tips[0].vertex != ends[0].vertex) ||
        (tips[1].u == ends[1].u && tips[1].vertex != ends[1].vertex))
    {
      continue;
    }
    if (map.kind == CurveKind::BSpline && map.spline) {
      const auto &poles = map.spline->poles;
      const bool increasing = (rim.edge.start < rim.edge.end) != reversed;
      work.visit(poles.size());
      if (std::adjacent_find(poles.begin(), poles.end(), [&](Vec3 a, Vec3 b) {
            return increasing ? a.x >= b.x : a.x <= b.x;
          }) != poles.end())
      {
        continue;
      }
    }
    else if (map.kind != CurveKind::Line) {
      continue;
    }
    const auto clears_wall = [&](Endpoint first, Endpoint last) {
      for (const Endpoint &tip : {first, last}) {
        if (!curve_interval_near_vertex(
                section->spatial, tip.u, tip.u, tip.position, tolerance / 16, work))
        {
          return false;
        }
      }
      if (first.u == last.u) {
        return true;
      }
      const Edge tail{0, 0, {first.vertex, last.vertex}, first.u, last.u};
      for (const TrimBorder &border : wall.borders) {
        work.visit();
        if (border.edge.id == rim.edge.id) {
          continue;
        }
        if (!spline_arcs_clear_at_shared_vertex(
                tail, section->spatial, border.edge, border.spatial, tolerance, work,
                [&](Id id, double) { return vertex(source, id)->position; }) &&
            !detail::fitted_uv_interiors_separate(
                projection, tail, border.map, border.edge, work.predicates, true))
        {
          return false;
        }
      }
      const Vec3 midpoint = evaluate(projection, std::midpoint(first.u, last.u));
      const auto where = wall.classifier.classify({midpoint.x, midpoint.y}, uv_tolerance,
                                                  work.predicates);
      work.visit(where.visited);
      return where.status == UVArrangementStatus::Success && !where.inside;
    };
    if (!clears_wall(tips[0], ends[0]) || !clears_wall(ends[1], tips[1])) {
      continue;
    }
    const Vec3 uv = evaluate(map, std::midpoint(rim.edge.start, rim.edge.end));
    const auto where = roof.classifier.classify({uv.x, uv.y}, uv_tolerance, work.predicates);
    work.visit(where.visited);
    if (where.status != UVArrangementStatus::Success || !where.inside ||
        !std::ranges::all_of(roof.borders, [&](const TrimBorder &border) {
          work.visit();
          return detail::fitted_uv_interiors_separate(
              map, rim.edge, border.map, border.edge, work.predicates, true);
        }))
    {
      continue;
    }
    require(rim.original, "Saved plane rim needs an original coedge");
    auto plane_map = rim.original->parameter_curve;
    if (!plane_map) {
      const auto mapped = planar_parameter_curve(rim.spatial, rim.edge, plane, tolerance / 4);
      if (!mapped) {
        continue;
      }
      plane_map = std::make_shared<const Curve>(*mapped);
    }
    detail::SplinePlaneFaceCuts result;
    for (int end = 0; end < 2; ++end) {
      const Id id = rim.edge.vertices[end];
      IntersectionEvent event{Id(end + 1), vertex(source, id)->position,
                              {{rim.edge.id, end_parameter(rim.edge, end)}}, id};
      for (const auto &contact : contacts) {
        if (contact.event.vertex == id) {
          for (const auto &attachment : contact.event.attachments) {
            if (attachment.edge != rim.edge.id) {
              event.attachments.push_back(attachment);
            }
          }
        }
      }
      result.events.push_back(std::move(event));
    }
    result.cuts.push_back({1, rim.spatial, rim.edge.start, rim.edge.end, 1, 2,
                           {{plane_face.id, rim.original->reversed, std::move(plane_map), tolerance, true},
                            {neighbor->face, neighbor->use->reversed, neighbor->use->parameter_curve,
                             tolerance, true},
                            {spline_face.id, false, neighbor->use->parameter_curve, tolerance, false}},
                           rim.edge.id});
    return result;
  }
  return {};
}

std::optional<detail::SplinePlaneFaceCuts> collect_open_mapped_section(
    const Model &source,
    const Face &spline_face,
    const Surface &spline,
    const SurfaceDomain &chart,
    const Face &plane_face,
    const Surface &plane,
    const SplinePlaneSectionCurves &previous,
    BoundaryPlaneOptions options,
    size_t max_cuts,
    size_t max_fit_segments,
    size_t max_verification_visits,
    size_t &chart_work,
    bool clip_wall = false,
    const SplineSurfacePlaneSections *known_isolines = nullptr)
try {
  if (!chart_work || !max_cuts || !max_fit_segments ||
      previous.verification_visits >= max_verification_visits)
  {
    return {};
  }
  const size_t prior_visits = previous.discovery.visited;
  const size_t prior_coefficients = previous.discovery.coefficient_updates;
  options.max_spline_visits -= std::min(options.max_spline_visits, prior_visits);
  options.max_spline_coefficient_updates -=
      std::min(options.max_spline_coefficient_updates, prior_coefficients);
  auto native = intersect_face_boundaries_plane(
      source, std::span(&spline_face.id, 1), plane, options);
  if (native.status != BoundaryPlaneStatus::Resolved || !native.coincident_edges.empty() ||
      std::any_of(native.edges.begin(), native.edges.end(), [](const auto &hit) {
        return hit.intersection.tangent;
      }))
  {
    return {};
  }
  std::map<Id, std::vector<const IntersectionEvent *>> edge_events;
  std::map<Id, std::array<const IntersectionEvent *, 2>> edge_ends;
  std::map<Id, IntersectionEvent> vertex_events;
  for (const IntersectionEvent &event : native.events) {
    if (event.attachments.size() != 1) {
      return {};
    }
    const auto &hit = event.attachments.front();
    if (!event.vertex) {
      edge_events[hit.edge].push_back(&event);
      continue;
    }
    const Edge *rim = edge(source, hit.edge);
    const Vertex *stored = vertex(source, event.vertex);
    if (!rim || !stored || event.position != stored->position ||
        vertex_at_trim_end(*rim, hit.parameter) != event.vertex)
    {
      return {};
    }
    auto &slot = edge_ends[hit.edge][hit.parameter == std::max(rim->start, rim->end)];
    if (slot) {
      return {};
    }
    slot = &event;
    auto [group, fresh] = vertex_events.try_emplace(event.vertex, event);
    if (!fresh) {
      group->second.attachments.push_back(hit);
    }
  }
  size_t contact_count = vertex_events.size();
  for (const auto &[id, events] : edge_events) {
    contact_count += events.size();
  }
  if (contact_count % 2 || (!clip_wall && (!contact_count || contact_count / 2 > max_cuts)) ||
      std::ranges::any_of(vertex_events, [](const auto &entry) {
        return entry.second.attachments.size() != 2;
      }))
  {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  ClipWork work{0, 0, options.max_junction_visits};
  size_t edges_left = options.max_edges;
  const auto roof = prepare_trim(source, spline_face, spline, &chart, edges_left, tolerance, work);
  const auto wall = prepare_trim(source, plane_face, plane, nullptr, edges_left, tolerance, work,
                                 true);
  const std::array projection_axes{wall.projection->axis(0), wall.projection->axis(1)};
  auto roof_chart = expand_spline_trim_chart(spline_face, roof, chart, work);
  const auto wall_bounds = bound_trim_outline(
      std::span(wall.borders).first(plane_face.outer.size()), work);
  auto wall_chart = wall_bounds ?
                              enclose_plane_chart(plane, *wall.projection, *wall_bounds, work) :
                              std::nullopt;
  if (!roof_chart || !wall_chart) {
    return {};
  }
  if (!clip_wall) {
    // An open section that ends on the spline trim only needs the part of
    // the infinite plane reachable from the spline chart. Bound that image
    // independently of how the distant cutter edges are parameterized.
    // The completed curves are still checked against the actual cutter.
    work.visit(spline.spline->poles.size());
    const auto image = bound_surface(*spline.spline, *roof_chart);
    auto local = image ? enclose_plane_chart(plane, *wall.projection, *image, work) : std::nullopt;
    if (local) {
      bool contained = true;
      for (int axis = 0; axis < 2; ++axis) {
        const double margin = (local->max[axis] - local->min[axis]) / 8;
        local->min[axis] = std::nextafter(local->min[axis] - margin, -INFINITY);
        local->max[axis] = std::nextafter(local->max[axis] + margin, INFINITY);
        contained &= wall_chart->min[axis] <= local->min[axis] &&
                     local->min[axis] < local->max[axis] &&
                     local->max[axis] <= wall_chart->max[axis];
      }
      if (contained) {
        wall_chart = local;
      }
    }
  }
  if (clip_wall && !known_isolines) {
    // Leave room for contour proof boxes around the finite rim. The original
    // trim classifier still determines which section intervals are retained.
    for (int axis = 0; axis < 2; ++axis) {
      const double padding = (wall_chart->max[axis] - wall_chart->min[axis]) / 8;
      const double low = wall_chart->min[axis] - padding;
      const double high = wall_chart->max[axis] + padding;
      if (std::isfinite(low) && std::isfinite(high)) {
        wall_chart->min[axis] = low;
        wall_chart->max[axis] = high;
      }
    }
  }
  std::vector<const TrimBorder *> wall_candidates;
  const SplinePlaneIsoline *active_isoline = nullptr;
  if (clip_wall) {
    if (known_isolines) {
      // Complete support isolation already accounts for every branch. If
      // just one strip can reach the finite cutter, focus the remaining
      // chart proof on it and leave the transverse knot interval intact.
      const SplinePlaneIsoline *active = nullptr;
      bool multiple = false;
      for (const auto &isoline : known_isolines->isolines) {
        work.visit(spline.spline->poles.size());
        const auto bounds = bound_surface(*spline.spline, spline_root_strip(isoline, chart));
        if (bounds && disjoint_bounds(*bounds, *wall_bounds, tolerance)) {
          continue;
        }
        if (active) {
          multiple = true;
          break;
        }
        active = &isoline;
      }
      if (active && !multiple) {
        active_isoline = active;
        const int fixed = active->fixed_axis;
        const double padding = (roof_chart->max[fixed] - roof_chart->min[fixed]) / 64;
        roof_chart->min[fixed] = std::max(roof_chart->min[fixed], active->root.lower - padding);
        roof_chart->max[fixed] = std::min(roof_chart->max[fixed], active->root.upper + padding);
      }
    }
    work.visit(spline.spline->poles.size());
    const auto roof_world = bound_surface(*spline.spline, *roof_chart);
    for (const TrimBorder &border : wall.borders) {
      if (border.rounded_plane_projection) {
        wall_candidates.push_back(&border);
        continue;
      }
      const auto bounds = bound_trim_curve(border.spatial, border.edge.start, border.edge.end, work);
      if (!roof_world || !bounds || !disjoint_bounds(*roof_world, *bounds, tolerance)) {
        wall_candidates.push_back(&border);
      }
    }
    for (int axis = 0; axis < 2; ++axis) {
      const double padding = (wall_chart->max[axis] - wall_chart->min[axis]) / 40;
      wall_chart->min[axis] = std::nextafter(wall_chart->min[axis] - padding, -INFINITY);
      wall_chart->max[axis] = std::nextafter(wall_chart->max[axis] + padding, INFINITY);
    }
  }
  const auto strictly_inside = [&](const FaceTrim &trim, const SurfaceDomain &box) {
    const auto location = trim.classifier.classify_enclosure(box.min, box.max, work.predicates);
    work.visit(location.visited);
    require(location.status == UVArrangementStatus::Success,
            "Could not isolate a section crossing from the opposite trim");
    return location.inside;
  };
  const auto match_roof_root = [&](const TrimBorder &border,
                                   const std::array<double, 2> &parameters,
                                   const SurfaceBounds &bounds) {
    const auto root_chart = enclose_plane_chart(plane, *wall.projection, bounds, work);
    if (!root_chart) {
      return false;
    }
    // Root identity is a property of the supporting plane. A root outside
    // the finite cutter can still be proved and then excluded by its trim.
    SurfaceDomain proof_chart = *wall_chart;
    for (int axis = 0; axis < 2; ++axis) {
      const double margin = 1024 * std::numeric_limits<double>::epsilon() *
                            std::max({1., std::abs(root_chart->min[axis]),
                                      std::abs(root_chart->max[axis])});
      proof_chart.min[axis] = std::min(proof_chart.min[axis], root_chart->min[axis] - margin);
      proof_chart.max[axis] = std::max(proof_chart.max[axis], root_chart->max[axis] + margin);
    }
    return prove_matching_trim_roots(
        border, spline, {plane, proof_chart}, parameters, *root_chart, work.predicates);
  };

  std::vector<detail::RegularTrimContact> contacts;
  std::set<Id> matched_vertices;
  size_t matched_roof_events = 0;
  bool has_relocated_rim_contact = false;
  for (const TrimBorder &border : roof.borders) {
    const auto ends = edge_ends.find(border.edge.id);
    const auto roots = ends == edge_ends.end() ?
                           bound_mapped_spline_plane_roots(
                               border.map, border.edge, spline, plane, work.predicates) :
                           detail::bound_vertex_trim_plane_roots(
                               border.map, border.edge, spline, plane,
                               {bool(ends->second[0]), bool(ends->second[1])}, work.predicates);
    auto &events = edge_events[border.edge.id];
    if (!roots) {
      return {};
    }
    std::sort(events.begin(), events.end(), [](const auto *a, const auto *b) {
      return a->attachments.front().parameter < b->attachments.front().parameter;
    });
    size_t next_event = 0;
    const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
    for (const auto &root : *roots) {
      // Trim preparation proved containment in this chart. Keep an outward
      // rounded endpoint enclosure inside its original knot limits.
      SurfaceDomain root_chart = root.chart;
      for (int axis = 0; axis < 2; ++axis) {
        root_chart.min[axis] = std::max(root_chart.min[axis], chart.min[axis]);
        root_chart.max[axis] = std::min(root_chart.max[axis], chart.max[axis]);
      }
      work.visit(spline.spline->poles.size());
      auto world = bound_surface(*spline.spline, root_chart);
      if (root.parameter[0] == low || root.parameter[1] == high) {
        if (ends == edge_ends.end() || (root.parameter[0] == low && root.parameter[1] == high)) {
          return {};
        }
        const IntersectionEvent *endpoint = ends->second[root.parameter[1] == high];
        if (!endpoint || !world || !bounds_near_vertex(*world, endpoint->position, tolerance / 16) ||
            !curve_interval_near_vertex(border.spatial, root.parameter[0], root.parameter[1],
                                        endpoint->position, tolerance, work) ||
            !matched_vertices.insert(endpoint->vertex).second)
        {
          return {};
        }
        ++matched_roof_events;
        if (clip_wall && !strictly_inside(
                             wall,
                             {{world->min[projection_axes[0]], world->min[projection_axes[1]]},
                              {world->max[projection_axes[0]], world->max[projection_axes[1]]}}))
        {
          continue;
        }
        const auto plane_uv = inverse_plane_chart(plane, *wall.projection, endpoint->position, work);
        const auto plane_root = enclose_plane_chart(plane, *wall.projection, *world, work);
        const Vec3 uv = evaluate(border.map, endpoint->attachments.front().parameter);
        const SurfaceUV lifted_uv{std::midpoint(root_chart.min[0], root_chart.max[0]),
                                  std::midpoint(root_chart.min[1], root_chart.max[1])};
        const auto lifted = evaluate_spline(*spline.spline, lifted_uv[0], lifted_uv[1]);
        const auto fit_uv = lifted ? inverse_plane_chart(plane, *wall.projection, lifted->position, work) :
                                     std::nullopt;
        if (!plane_uv || !plane_root || !fit_uv ||
            (!clip_wall && disjoint_bounds(*world, *wall_bounds, tolerance)))
        {
          return {};
        }
        detail::RegularTrimContact contact{
            vertex_events.at(endpoint->vertex), {*plane_uv, {uv.x, uv.y}}, {*plane_root, root_chart}};
        contact.fit_maps = std::array{*fit_uv, lifted_uv};
        contacts.push_back(std::move(contact));
        continue;
      }
      if (next_event == events.size()) {
        return {};
      }
      IntersectionEvent event = *events[next_event++];
      auto &attachment = event.attachments.front();
      if (border.spatial.kind == CurveKind::Line) {
        work.visit();
        const auto represented = detail::represented_line_plane_crossing(
            border.spatial, border.edge, plane, attachment.parameter, tolerance);
        if (represented) {
          // This is the same exact Cartesian point selected when the
          // neighboring planar face discovers the original rim crossing.
          attachment.parameter = represented->first;
          attachment.rounded_line_point = true;
          event.position = represented->second;
        }
      }
      double t = attachment.parameter;
      Curve point;
      point.origin = event.position;
      const auto rounded = attachment.rounded_spline_root;
      if (clip_wall && rounded && wall_bounds && world &&
          disjoint_bounds(*world, *wall_bounds, tolerance))
      {
        // The lifted and spatial trims can place their roots slightly
        // differently. If both complete enclosures clear the finite face,
        // neither root can supply a junction in this pair.
        const auto original = bound_trim_curve(
            border.spatial, rounded->lower, rounded->upper, work);
        if (original && disjoint_bounds(*original, *wall_bounds, tolerance)) {
          ++matched_roof_events;
          continue;
        }
      }
      std::optional<detail::LinePlaneRoot> line_root;
      if (border.spatial.kind == CurveKind::Line) {
        work.visit();
        const auto incidence = detail::exact::line_plane_sign(plane, point, 0);
        const bool on_line = exact_point(border.spatial, t, event.position, work);
        if (!incidence) {
          return {};
        }
        if (*incidence || !on_line) {
          line_root = detail::isolate_line_plane_root(plane, border.spatial, [&] { work.visit(); });
          if (!line_root || !(line_root->lower <= t && t <= line_root->upper)) {
            return {};
          }
          if (!*incidence &&
              detail::rounded_line_point_parameter(
                  border.spatial, border.edge, event.position, tolerance) == t)
          {
            attachment.rounded_line_point = true;
          }
          // A native evaluation can round off either carrier. Keep that
          // ordinary attachment only when its parameter is the certified
          // representative of the original line/plane root.
          else if ((!on_line && evaluate(border.spatial, t) != event.position) ||
                   t != line_root->parameter ||
                   !curve_interval_near_vertex(border.spatial, line_root->lower, line_root->upper,
                                               event.position, tolerance / 16, work))
          {
            return {};
          }
        }
      }
      const double native_low = rounded ? rounded->lower : line_root ? line_root->lower : t;
      const double native_high = rounded ? rounded->upper : line_root ? line_root->upper : t;
      const bool bracketed = root.parameter[0] <= native_low && native_high <= root.parameter[1];
      std::optional<SharedSplinePlaneContact> shared_contact;
      if (!bracketed) {
        const std::array shared{std::min(root.parameter[0], native_low),
                                std::max(root.parameter[1], native_high)};
        // Fitted spline trims can use their full distance allowance. A
        // separate contraction below must still prove one common crossing.
        const long double distance = border.spatial.kind == CurveKind::BSpline ?
                                         tolerance : (long double)tolerance / 16;
        const auto neighborhood = bound_trim_curve(border.spatial, shared[0], shared[1], work);
        bool unchanged = false;
        if (world && neighborhood && bounds_near_vertex(*neighborhood, event.position, distance)) {
          const auto spatial = bound_trim_curve(border.spatial, native_low, native_high, work);
          if (!spatial) {
            return {};
          }
          for (int axis = 0; axis < 3; ++axis) {
            world->min[axis] = std::min(spatial->min[axis], world->min[axis]);
            world->max[axis] = std::max(spatial->max[axis], world->max[axis]);
          }
          // One transverse root through the interpolation relates the lift
          // to the unchanged spatial attachment on this edge.
          unchanged = match_roof_root(border, shared, *world);
        }
        if (!unchanged) {
          shared_contact = shared_spline_plane_contact(
              source, spline_face, border, plane, event, root.parameter, options, native, work);
          if (!shared_contact) {
            return {};
          }
          t = attachment.parameter = shared_contact->parameter;
          has_relocated_rim_contact = true;
          attachment.rounded_spline_root.reset();
          event.position = shared_contact->position;
          for (int axis = 0; axis < 2; ++axis) {
            root_chart.min[axis] = std::min(root_chart.min[axis], shared_contact->chart.min[axis]);
            root_chart.max[axis] = std::max(root_chart.max[axis], shared_contact->chart.max[axis]);
          }
          work.visit(spline.spline->poles.size());
          world = bound_surface(*spline.spline, root_chart);
        }
      }
      if (rounded && !shared_contact) {
        // Recheck the native witness before reusing its graph position.
        const SplinePlaneRoot witness{t, rounded->lower, rounded->upper, false};
        if (rounded->plane != plane.id) {
          return {};
        }
        const auto represented = rounded->canonical_affine ?
                                     detail::canonical_affine_spline_plane_root(
                                         border.spatial, plane, witness, tolerance, work.predicates) :
                                     detail::represented_spline_plane_root(
                                         border.spatial, plane, witness, tolerance);
        if (represented != event.position ||
            !curve_interval_near_vertex(
                border.spatial, witness.lower, witness.upper, event.position, tolerance, work))
        {
          return {};
        }
      }
      else if (!shared_contact && !line_root &&
               (detail::exact::line_plane_sign(plane, point, 0) != 0 ||
                !exact_point(border.spatial, t, event.position, work)))
      {
        if (evaluate(border.spatial, t) != event.position) {
          return {};
        }
        if (border.spatial.kind == CurveKind::Cubic ||
            border.spatial.kind == CurveKind::RationalQuadratic)
        {
          // The native carrier and its lift can round to different points.
          // Reuse the original edge parameter only after proving one root
          // throughout the interpolation between both representations.
          if (!curve_interval_near_vertex(border.spatial, root.parameter[0], root.parameter[1],
                                          event.position, tolerance / 16, work) ||
              (bracketed && (!world || !match_roof_root(border, root.parameter, *world))))
          {
            return {};
          }
        }
        else if (border.spatial.kind != CurveKind::BSpline) {
          return {};
        }
        else if (bracketed) {
          if (native.spline_visits >= options.max_spline_visits ||
              native.spline_coefficient_updates >= options.max_spline_coefficient_updates)
          {
            return {};
          }
          // The stored Cartesian evaluation can round off the plane. Verify
          // a simple root on the original carrier inside the chart contact.
          const Edge band{0, 0, {}, root.parameter[0], root.parameter[1]};
          const auto certificate = intersect_spline_plane(
              border.spatial, band, plane,
              {tolerance / 16, options.max_spline_visits - native.spline_visits,
               options.max_spline_coefficient_updates - native.spline_coefficient_updates, true});
          native.spline_visits += certificate.visited;
          native.spline_coefficient_updates += certificate.coefficient_updates;
          if (certificate.status != SplinePlaneStatus::Complete || certificate.roots.size() != 1 ||
              certificate.roots.front().tangent ||
              !(band.start < certificate.roots.front().lower &&
                certificate.roots.front().upper < band.end) ||
              !curve_interval_near_vertex(
                  border.spatial, band.start, band.end, event.position, tolerance / 16, work))
          {
            return {};
          }
        }
      }
      const auto p = inverse_plane_chart(plane, *wall.projection, event.position, work);
      const Vec3 q = evaluate(border.map, t);
      const auto wall_root = world ?
                                 enclose_plane_chart(plane, *wall.projection, *world, work) :
                                 std::nullopt;
      if (!p || !wall_root) {
        return {};
      }
      ++matched_roof_events;
      if (!clip_wall && wall_bounds && disjoint_bounds(*world, *wall_bounds, tolerance)) {
        // The open section would end outside the finite plane face. Let the
        // clipped pass find the actual plane-rim crossing before tracing.
        return {};
      }
      if (!clip_wall || strictly_inside(
                            wall,
                            {{world->min[projection_axes[0]], world->min[projection_axes[1]]},
                             {world->max[projection_axes[0]], world->max[projection_axes[1]]}}))
      {
        detail::RegularTrimContact contact{event, {*p, {q.x, q.y}}, {*wall_root, root_chart}};
        if (shared_contact) {
          const auto plane_uv = inverse_plane_chart(
              plane, *wall.projection, shared_contact->junction, work);
          if (!plane_uv) {
            return {};
          }
          const auto &box = shared_contact->chart;
          const SurfaceUV uv{std::midpoint(box.min[0], box.max[0]),
                             std::midpoint(box.min[1], box.max[1])};
          contact.fit_maps = std::array{*plane_uv, uv};
        }
        else if (!bracketed) {
          // Fit on the proved lifted root. The canonical spatial attachment
          // and its two chart maps still define the published endpoint.
          const SurfaceUV lifted_uv{std::midpoint(root_chart.min[0], root_chart.max[0]),
                                    std::midpoint(root_chart.min[1], root_chart.max[1])};
          if (const auto lifted = evaluate_spline(*spline.spline, lifted_uv[0], lifted_uv[1])) {
            if (const auto plane_uv = inverse_plane_chart(
                    plane, *wall.projection, lifted->position, work))
            {
              contact.fit_maps = std::array{*plane_uv, lifted_uv};
            }
          }
        }
        contacts.push_back(std::move(contact));
      }
    }
    if (next_event != events.size()) {
      return {};
    }
  }
  if (matched_roof_events != contact_count) {
    return {};
  }
  if (clip_wall) {
    const SurfacePatch target{spline, *roof_chart};
    for (const TrimBorder *candidate : wall_candidates) {
      const TrimBorder &border = *candidate;
      const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
      auto projected = border.rounded_plane_projection ?
                           detail::bound_projected_planar_trim_roots(
                               border.spatial, {low, high}, plane, wall.projection->omitted,
                               target, chart_work) :
                           std::nullopt;
      if (border.rounded_plane_projection && !projected) {
        return {};
      }
      if (projected && projected->empty()) {
        continue;
      }
      const auto roots = bound_curve_surface_roots(border.spatial, {low, high}, target, chart_work);
      if (!roots || (projected && roots->size() != projected->size())) {
        return {};
      }
      for (size_t i = 0; i < roots->size(); ++i) {
        auto root = (*roots)[i];
        if (projected) {
          auto &family = (*projected)[i];
          for (int refine = 0; refine < 8 && chart_work; ++refine) {
            --chart_work;
            const auto proof = detail::bound_projected_planar_trim_patch(
                border.spatial, family.parameter, plane, wall.projection->omitted,
                {spline, family.chart});
            if (proof.status != SurfacePatchStatus::UniqueRoot) {
              break;
            }
            family = {{proof.enclosure[0].min[0], proof.enclosure[0].max[0]}, proof.enclosure[1]};
          }
          // Ordered isolated roots relate the immutable edge parameter to the
          // crossing on the exact plane without relying on position snapping.
          if ((i && (*projected)[i - 1].parameter[1] >= family.parameter[0]) ||
              (i && (*roots)[i - 1].parameter[1] >= root.parameter[0]) ||
              root.parameter[1] < family.parameter[0] ||
              family.parameter[1] < root.parameter[0] ||
              root.chart.max[0] < family.chart.min[0] || family.chart.max[0] < root.chart.min[0] ||
              root.chart.max[1] < family.chart.min[1] || family.chart.max[1] < root.chart.min[1])
          {
            return {};
          }
        }
        for (int i = 0; i < 8 && chart_work; ++i) {
          --chart_work;
          const auto proof = detail::bound_trim_surface_patch(
              border.spatial, root.parameter, {spline, root.chart}, nullptr);
          if (proof.status != SurfacePatchStatus::UniqueRoot) {
            break;
          }
          root = {{proof.enclosure[0].min[0], proof.enclosure[0].max[0]}, proof.enclosure[1]};
        }
        const auto &enclosure = projected ? (*projected)[i] : root;
        if (!strictly_inside(roof, enclosure.chart)) {
          continue;
        }
        if (contacts.size() >= options.max_events) {
          return {};
        }
        double t = std::midpoint(root.parameter[0], root.parameter[1]);
        SurfaceUV q{std::midpoint(root.chart.min[0], root.chart.max[0]),
                    std::midpoint(root.chart.min[1], root.chart.max[1])};
        std::optional<Vec3> point;
        std::optional<int> exact_line_contact_side;
        bool rounded_line_point = false;
        const auto visit = [&]() { work.visit(); };
        if (border.spatial.kind == CurveKind::Line) {
          work.visit(2);
          if (detail::exact::line_plane_sign(plane, border.spatial, 0) == 0 &&
              detail::exact::line_plane_sign(plane, border.spatial, 1) == 0)
          {
            // A simple chart coordinate inside the isolated root box can
            // yield an exact spatial line witness even when its Cartesian
            // position rounds. Test both the sample and its native parameter.
            const auto coordinate = [&](int axis) {
              for (int bits = 0; bits <= std::numeric_limits<double>::digits; ++bits) {
                work.visit();
                const double scaled = std::ldexp(q[axis], bits);
                if (!std::isfinite(scaled)) {
                  break;
                }
                const double value = std::ldexp(std::round(scaled), -bits);
                if (root.chart.min[axis] <= value && value <= root.chart.max[axis]) {
                  return value;
                }
              }
              return q[axis];
            };
            const Vec3 uv{coordinate(0), coordinate(1), 0};
            const auto sample = detail::exact_spline_chart_point(*spline.spline, uv, visit);
            const auto contact = sample ?
                                     detail::interior_line_spline_contact(
                                         border.spatial, border.edge, *sample, tolerance, visit) :
                                     std::nullopt;
            if (contact) {
              const auto within = [&](double bound, bool lower) {
                auto side = contact->numerator;
                work.visit();
                return detail::exact::accumulate_scaled(side, contact->denominator, -bound) &&
                       (side.back() == 0 ||
                        (side.back() > 0) == (lower == (contact->denominator.back() > 0)));
              };
              if (within(root.parameter[0], true) && within(root.parameter[1], false)) {
                point = contact->position;
                t = contact->parameter;
                q = {uv.x, uv.y};
                // Use the same attachment form as the adjacent face when
                // the homogeneous contact has an exact Cartesian position.
                bool represented = true;
                for (int axis = 0; axis < 3 && represented; ++axis) {
                  visit();
                  auto residual = (*sample)[axis];
                  represented = detail::exact::accumulate_scaled(
                                    residual, (*sample)[3], -(*point)[axis]) &&
                                residual.back() == 0;
                }
                if (!represented || !exact_point(border.spatial, t, *point, work)) {
                  rounded_line_point = true;
                  if (!represented ||
                      detail::rounded_line_point_parameter(
                          border.spatial, border.edge, *point, tolerance) != t)
                  {
                    exact_line_contact_side = 1;
                  }
                }
              }
            }
          }
        }
        if (projected) {
          point = evaluate(border.spatial, t);
        }
        if (!point) {
          point = detail::exact_plane_point(
              evaluate(border.spatial, t), plane, tolerance / 16, visit);
        }
        if (!point && border.spatial.kind == CurveKind::Line &&
            detail::exact::line_plane_sign(plane, border.spatial, 0) == 0 &&
            detail::exact::line_plane_sign(plane, border.spatial, 1) == 0)
        {
          // The entire original rim lies on the plane. Preserve the native
          // root's parameter even when its Cartesian evaluation must round.
          point = evaluate(border.spatial, t);
        }
        if (!point || !(low < t && t < high) ||
            !curve_interval_near_vertex(
                border.spatial, enclosure.parameter[0], enclosure.parameter[1], *point, tolerance, work))
        {
          return {};
        }
        const auto p = inverse_plane_chart(plane, *wall.projection, *point, work);
        const auto world = bound_trim_curve(
            border.spatial, enclosure.parameter[0], enclosure.parameter[1], work);
        const auto wall_root = world ?
                                   enclose_plane_chart(plane, *wall.projection, *world, work) :
                                   std::nullopt;
        if (!p || !wall_root) {
          return {};
        }
        contacts.push_back({{0, *point, {{border.edge.id, t, rounded_line_point}}},
                            {*p, q},
                            {*wall_root, enclosure.chart},
                            exact_line_contact_side});
      }
    }
    // If the plane's finite boundary contributes no crossings, its trim
    // witnesses still decide which of the spline's complete spans to retain.
  }
  if (!clip_wall && !active_isoline && contacts.size() == 2) {
    const size_t allowance = std::min(work.predicates / 2, size_t(65536));
    ClipWork proof{0, 0, allowance};
    std::optional<detail::SplinePlaneFaceCuts> reused;
    try {
      reused = collect_saved_axial_plane_rim(
          source, spline_face, spline, roof, plane_face, plane, wall, contacts, tolerance, proof);
    }
    catch (const std::runtime_error &) {
      // The ordinary solver still has work available for another proof.
    }
    work.visit(allowance - proof.predicates);
    if (reused) {
      reused->spline_visits = prior_visits + native.spline_visits;
      reused->spline_coefficient_updates = prior_coefficients + native.spline_coefficient_updates;
      reused->junction_visits = options.max_junction_visits - work.predicates;
      reused->verification_visits = previous.verification_visits;
      return reused;
    }
  }
  PlanarQuadricGraphOptions fit_options;
  fit_options.discovery = options;
  if (has_relocated_rim_contact) {
    // A regular fit can stay within the model tolerance while crossing the
    // original rim. Leave a much smaller fitting allowance at shallow joins
    // that needed separate exact and stored endpoints.
    fit_options.discovery.tolerance.distance /= 16;
  }
  fit_options.charts = {*wall_chart, *roof_chart};
  fit_options.max_map_segments = max_fit_segments;
  fit_options.max_intervals = max_cuts;
  size_t fitting_work = max_verification_visits - previous.verification_visits;
  std::optional<detail::RegularSurfaceCuts> solved;
  const bool affine_isoline = active_isoline &&
      (active_isoline->fixed_axis == 0 ? spline.spline->v_degree : spline.spline->u_degree) == 1;
  if (affine_isoline) {
    solved = fit_clipped_isoline({&plane_face, &spline_face}, {&plane, &spline},
                                {&wall, &roof}, chart, *active_isoline, contacts,
                                tolerance, fitting_work, work);
  }
  if (!solved && !active_isoline) {
    solved = fit_translated_section_from_contacts({&plane_face, &spline_face}, {&plane, &spline},
                                                  {&wall, &roof}, chart, contacts,
                                                  tolerance, fitting_work, work);
  }
  if (!solved) {
    solved = detail::collect_trimmed_regular_branches(source,
                                                      {plane_face.id, spline_face.id},
                                                      fit_options,
                                                      contacts,
                                                      {clip_wall ? &wall.classifier : nullptr,
                                                       &roof.classifier},
                                                      chart_work,
                                                      fitting_work,
                                                      work.predicates,
                                                      clip_wall ? &projection_axes : nullptr);
  }
  if (!solved && active_isoline && !affine_isoline) {
    solved = fit_clipped_isoline({&plane_face, &spline_face}, {&plane, &spline},
                                {&wall, &roof}, chart, *active_isoline, contacts,
                                tolerance, fitting_work, work);
  }
  if (!solved) {
    return {};
  }
  if (has_relocated_rim_contact &&
      !relocated_section_clears_rim(source, spline_face.id, roof, *solved, fitting_work))
  {
    return {};
  }
  if (!clip_wall) {
    for (const IntersectionCurve &cut : solved->cuts) {
      const auto bounds = bound_trim_curve(cut.curve, cut.start, cut.end, work);
      if (!bounds || !planar_trim_contains_bounds(wall, *bounds, 16 * tolerance, work)) {
        return {};
      }
    }
  }
  return detail::SplinePlaneFaceCuts{std::move(solved->events),
                                     std::move(solved->cuts),
                                     prior_visits + native.spline_visits,
                                     prior_coefficients + native.spline_coefficient_updates,
                                     options.max_junction_visits - work.predicates,
                                     max_verification_visits - fitting_work,
                                     solved->segments};
}
catch (const std::runtime_error &) {
  return {};
}

bool monotone_spline_plane_chart(const RationalBSplineSurface &spline,
                                 const Surface &plane,
                                 const SurfaceDomain &chart,
                                 ClipWork &work)
{
  constexpr int max_degree = detail::max_exact_spline_degree;
  const int p = spline.u_degree, q = spline.v_degree;
  if (p < 1 || p > max_degree || q < 1 || q > max_degree) {
    return false;
  }
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(plane, visit);
  std::array<int, 2> direction{};
  std::array<bool, 2> monotone{true, true};
  const auto parameters = [](int degree, int index, double low, double high) {
    std::array<double, max_degree> values{};
    std::fill_n(values.begin(), degree - index, low);
    std::fill_n(values.begin() + degree - index, index, high);
    return values;
  };
  for (size_t v = q; v < spline.v_count; ++v) {
    visit();
    const double low_v = std::max(chart.min[1], spline.v_knots[v]);
    const double high_v = std::min(chart.max[1], spline.v_knots[v + 1]);
    if (low_v >= high_v) {
      continue;
    }
    for (size_t u = p; u < spline.u_count; ++u) {
      visit();
      const double low_u = std::max(chart.min[0], spline.u_knots[u]);
      const double high_u = std::min(chart.max[0], spline.u_knots[u + 1]);
      if (low_u >= high_u) {
        continue;
      }
      // Every blossom in this rectangle has the same positive knot
      // denominator. Its height numerator gives exact Bézier controls.
      std::vector<Expansion> controls;
      controls.reserve((p + 1) * (q + 1));
      for (int j = 0; j <= q; ++j) {
        const auto v_values = parameters(q, j, low_v, high_v);
        for (int i = 0; i <= p; ++i) {
          const auto u_values = parameters(p, i, low_u, high_u);
          const auto point = detail::exact_homogeneous_blossom(
              spline.v_knots, v, std::span(v_values).first(q), [&](size_t row) {
                return detail::exact_homogeneous_blossom(
                    spline.u_knots, u, std::span(u_values).first(p), [&](size_t column) {
                      const size_t index = row * spline.u_count + column;
                      return detail::exact_spline_control(spline.poles[index], spline.weights[index], visit);
                    }, visit);
              }, visit);
          controls.push_back(height(point));
        }
      }
      const auto compare = [&](int axis, size_t a, size_t b) {
        if (!monotone[axis]) {
          return;
        }
        auto difference = controls[b];
        visit();
        if (!detail::exact::accumulate_scaled(difference, controls[a], -1)) {
          monotone[axis] = false;
        }
        else if (difference.back()) {
          const int sign = difference.back() > 0 ? 1 : -1;
          monotone[axis] = !direction[axis] || direction[axis] == sign;
          direction[axis] = sign;
        }
      };
      for (int j = 0; j <= q; ++j) {
        for (int i = 0; i <= p; ++i) {
          const size_t a = j * (p + 1) + i;
          if (i < p) {
            compare(0, a, a + 1);
          }
          if (j < q) {
            compare(1, a, a + p + 1);
          }
        }
      }
      if (!monotone[0] && !monotone[1]) {
        return false;
      }
    }
  }
  return (monotone[0] && direction[0]) || (monotone[1] && direction[1]);
}

bool monotone_trim_clears_plane(const Surface &support,
                                const Surface &plane,
                                const FaceTrim &trim,
                                const SurfaceDomain &occupied,
                                ClipWork &work)
try {
  const auto &spline = *support.spline;
  const std::array poles{spline.u_count, spline.v_count};
  const std::array degree{spline.u_degree, spline.v_degree};
  const std::array knots{&spline.u_knots, &spline.v_knots};
  std::array<size_t, 2> first, count;
  for (int axis = 0; axis < 2; ++axis) {
    const auto &k = *knots[axis];
    if (!(k[degree[axis]] <= occupied.min[axis] && occupied.min[axis] < occupied.max[axis] &&
          occupied.max[axis] <= k[poles[axis]]))
    {
      return false;
    }
    const auto begin = k.begin() + degree[axis], end = k.begin() + poles[axis] + 1;
    first[axis] = std::upper_bound(begin, end, occupied.min[axis]) - begin - 1;
    const size_t last = std::lower_bound(begin, end, occupied.max[axis]) - k.begin() - 1;
    count[axis] = last - first[axis] + 1;
  }
  const auto visit = [&]() { work.visit(); };
  const auto height = detail::exact_plane_height(plane, visit);
  std::vector<Expansion> weighted;
  if (count[0] > work.predicates / count[1]) {
    return false;
  }
  weighted.reserve(count[0] * count[1]);
  for (size_t v = first[1]; v < first[1] + count[1]; ++v) {
    for (size_t u = first[0]; u < first[0] + count[0]; ++u) {
      const size_t i = v * spline.u_count + u;
      weighted.push_back(height(detail::exact_spline_control(spline.poles[i], spline.weights[i], visit)));
    }
  }
  // The homogeneous height numerator has the plane height's sign. Its
  // derivative coefficients are adjacent weighted-height differences scaled
  // by positive knot intervals. Only controls active in the occupied chart
  // can contribute to the derivative there.
  const auto monotone = [&](int axis) {
    const size_t stride = axis == 0 ? 1 : count[0];
    int direction = 0;
    for (size_t i = 0; i < weighted.size(); ++i) {
      if ((i / stride) % count[axis] + 1 == count[axis]) {
        continue;
      }
      auto difference = weighted[i + stride];
      work.visit();
      if (!detail::exact::accumulate_scaled(difference, weighted[i], -1)) {
        return false;
      }
      if (!difference.back()) {
        continue;
      }
      const int sign = difference.back() > 0 ? 1 : -1;
      if (direction && sign != direction) {
        return false;
      }
      direction = sign;
    }
    return direction != 0;
  };
  if (!monotone(0) && !monotone(1) &&
      !monotone_spline_plane_chart(spline, plane, occupied, work))
  {
    return false;
  }
  // Along every line in the proved chart direction, the numerator is
  // monotone. Each interval of a line inside the face ends on its trim,
  // so a single strict sign on all the trims excludes an interior root.
  const auto domain = *spline_domain(spline);
  int sign = 0;
  for (const auto &border : trim.borders) {
    const auto roots = bound_mapped_spline_plane_roots(
        border.map, border.edge, support, plane, work.predicates);
    if (!roots || !roots->empty()) {
      return false;
    }
    const double mid = std::midpoint(border.edge.start, border.edge.end);
    const auto uv = bound_trim_curve(border.map, mid, mid, work);
    if (!uv) {
      return false;
    }
    SurfaceDomain chart;
    for (int axis = 0; axis < 2; ++axis) {
      chart.min[axis] = std::max(uv->min[axis], domain[axis].min);
      chart.max[axis] = std::min(uv->max[axis], domain[axis].max);
    }
    work.visit(spline.poles.size());
    const auto box = bound_surface(spline, chart);
    if (!box) {
      return false;
    }
    for (int corner = 0; corner < 8; ++corner) {
      Curve point;
      for (int axis = 0; axis < 3; ++axis) {
        point.origin[axis] = corner & (1 << axis) ? box->max[axis] : box->min[axis];
      }
      work.visit();
      const int current = detail::exact::line_plane_sign(plane, point, 0).value_or(0);
      if (!current || (sign && current != sign)) {
        return false;
      }
      sign = current;
    }
  }
  return sign != 0;
}
catch (const std::runtime_error &) {
  return false;
}

bool prove_finite_spline_plane_separation(const Model &source,
                                           const Face &spline_face,
                                           const Surface &spline,
                                           const SurfaceDomain &chart,
                                           const Face &plane_face,
                                           const Surface &plane,
                                           BoundaryPlaneOptions options,
                                           size_t &boxes,
                                           ClipWork &work)
try {
  size_t edges = options.max_edges;
  const auto roof = prepare_trim(
      source, spline_face, spline, &chart, edges, options.tolerance.distance, work);
  const auto wall = prepare_trim(
      source, plane_face, plane, nullptr, edges, options.tolerance.distance, work, true);
  const auto occupied_chart = expand_spline_trim_chart(spline_face, roof, chart, work);
  if (!occupied_chart) {
    return false;
  }
  const size_t allowance = std::min(work.predicates / 2, size_t(65536));
  ClipWork monotone_work{0, 0, allowance};
  const bool monotone = monotone_trim_clears_plane(spline, plane, roof, *occupied_chart, monotone_work);
  work.predicates -= allowance - monotone_work.predicates;
  if (monotone) {
    return true;
  }
  return wall.projection &&
         detail::certify_spline_plane_clearance(
             *spline.spline,
             *occupied_chart,
             &roof.classifier,
             plane,
             {{wall.projection->axis(0), wall.projection->axis(1)}, {}, &wall.classifier},
             boxes,
             work.predicates);
}
catch (const std::runtime_error &) {
  return false;
}

struct PreparedSplinePair {
  std::array<FaceTrim, 2> trims;
  std::array<SurfaceDomain, 2> charts;
};

std::optional<PreparedSplinePair> prepare_spline_pair(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    ClipWork &work)
{
  size_t edges_left = options.max_edges;
  const double tolerance = options.tolerance.distance;
  PreparedSplinePair result{{prepare_trim(source, *faces[0], *supports[0], &charts[0],
                                          edges_left, tolerance, work),
                             prepare_trim(source, *faces[1], *supports[1], &charts[1],
                                          edges_left, tolerance, work)},
                            charts};
  for (int side = 0; side < 2; ++side) {
    const auto chart = expand_spline_trim_chart(*faces[side], result.trims[side], charts[side], work);
    if (!chart) {
      return {};
    }
    result.charts[side] = *chart;
  }
  return result;
}

bool prove_finite_spline_pair_separation(const Model &source,
                                         const std::array<const Face *, 2> &faces,
                                         const std::array<const Surface *, 2> &supports,
                                         const std::array<SurfaceDomain, 2> &charts,
                                         const BoundaryPlaneOptions &options,
                                         size_t &boxes,
                                         ClipWork &work,
                                         int max_depth)
try {
  const auto prepared = prepare_spline_pair(source, faces, supports, charts, options, work);
  if (!prepared) {
    return false;
  }
  const auto proof = detail::certify_trimmed_surface_clearance(
      {{{*supports[0], prepared->charts[0]}, {*supports[1], prepared->charts[1]}}},
      {&prepared->trims[0].classifier, &prepared->trims[1].classifier},
      {boxes, 1, max_depth},
      work.predicates);
  boxes -= proof.visited;
  return proof.status == SurfacePatchCoverageStatus::Complete;
}
catch (const std::runtime_error &) {
  return false;
}

bool have_a_common_trim_vertex(const Model &source,
                               const std::array<const Face *, 2> &faces,
                               size_t &work)
{
  std::set<Id> first;
  for (int side = 0; side < 2; ++side) {
    const auto shares_loop = [&](const auto &loop) {
      for (const Coedge &use : loop) {
        if (!work) {
          break;
        }
        --work;
        const auto &vertices = edge(source, use.edge)->vertices;
        if (side == 0) {
          first.insert(vertices.begin(), vertices.end());
        }
        else if (first.contains(vertices[0]) || first.contains(vertices[1])) {
          return true;
        }
      }
      return false;
    };
    if (shares_loop(faces[side]->outer) || std::ranges::any_of(faces[side]->holes, shares_loop)) {
      return true;
    }
  }
  return false;
}

std::optional<detail::RegularSurfaceCuts> collect_open_spline_pair_section(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    const detail::SplinePlanePairCache *plane_cache)
try {
  if (!chart_work || !fitting_work || !options.discovery.max_junction_visits) {
    return {};
  }
  ClipWork work{0, 0, options.discovery.max_junction_visits};
  const auto prepared = prepare_spline_pair(source, faces, supports, charts, options.discovery, work);
  if (!prepared) {
    return {};
  }
  options.charts = prepared->charts;
  auto result = detail::collect_trimmed_spline_section(source,
                                                      {faces[0]->id, faces[1]->id},
                                                      options,
                                                      {&prepared->trims[0].classifier,
                                                       &prepared->trims[1].classifier},
                                                      chart_work,
                                                      fitting_work,
                                                      work.predicates,
                                                      plane_cache);
  if (result) {
    result->junction_visits = options.discovery.max_junction_visits - work.predicates;
  }
  return result;
}
catch (const std::runtime_error &) {
  return {};
}

/** Equal weights and one exact translation between control rows make this
 * chart axis a straight sweep. Parallel sweeps can meet along open rulings,
 * so try the trim-contact path before searching for closed contours. */
bool parallel_spline_sweeps(const RationalBSplineSurface &first,
                           const RationalBSplineSurface &second,
                           size_t &work)
{
  const auto direction = [&](const RationalBSplineSurface &spline, int axis) -> std::optional<Vec3> {
    const int degree = axis == 0 ? spline.u_degree : spline.v_degree;
    const size_t count = axis == 0 ? spline.u_count : spline.v_count;
    const size_t width = axis == 0 ? spline.v_count : spline.u_count;
    if (degree != 1 || count != 2 || width > std::min(work / 16, size_t(512))) {
      return {};
    }
    const size_t stride = axis == 0 ? 1 : spline.u_count;
    const Vec3 sweep = spline.poles[stride] - spline.poles.front();
    if (sweep == Vec3{}) {
      return {};
    }
    for (size_t i = 0; i < width; ++i) {
      --work;
      const size_t p = axis == 0 ? i * spline.u_count : i;
      const size_t q = p + stride;
      if (spline.weights[p] != spline.weights[q]) {
        return {};
      }
      for (int component = 0; component < 3; ++component) {
        if (product_sum_sign({{spline.poles[q][component]}, {-spline.poles[p][component]},
                              {-sweep[component]}}) != 0)
        {
          return {};
        }
      }
    }
    return sweep;
  };
  const std::array a{direction(first, 0), direction(first, 1)};
  const std::array b{direction(second, 0), direction(second, 1)};
  for (const auto &v : a) {
    for (const auto &w : b) {
      if (!v || !w || !work) {
        continue;
      }
      --work;
      bool parallel = true;
      for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        parallel &= product_sum_sign({{(*v)[i], (*w)[j]}, {-(*v)[j], (*w)[i]}}) == 0;
      }
      if (parallel) {
        return true;
      }
    }
  }
  return false;
}
SurfaceDomain expanded_quadric_chart(SurfaceDomain chart, SurfaceKind kind)
{
  for (int axis = 0; axis < 2; ++axis) {
    const double span = chart.max[axis] - chart.min[axis];
    const double pi = std::numbers::pi;
    double margin = axis == 0 ? std::min(span / 40, (2 * pi - span) / 4) : span / 40;
    if (axis == 1 && kind == SurfaceKind::Sphere) {
      margin = std::min(margin, (pi / 2 - std::max(std::abs(chart.min[axis]),
                                                  std::abs(chart.max[axis]))) / 4);
    }
    if (axis == 1 && kind == SurfaceKind::Cone) {
      margin = std::min(margin, (1 - chart.max[axis]) / 4);
    }
    chart.min[axis] = std::nextafter(chart.min[axis] - margin, -INFINITY);
    chart.max[axis] = std::nextafter(chart.max[axis] + margin, INFINITY);
  }
  return chart;
}

SurfaceUV chart_midpoint(const SurfaceDomain &box)
{
  return {std::midpoint(box.min[0], box.max[0]), std::midpoint(box.min[1], box.max[1])};
}

bool crossing_inside_trim(const FaceTrim &trim, const SurfaceDomain &box, ClipWork &work)
{
  const auto location = trim.classifier.classify_enclosure(box.min, box.max, work.predicates);
  work.visit(location.visited);
  require(location.status == UVArrangementStatus::Success,
          "Could not separate the crossing from the opposite trim");
  return location.inside;
}

std::optional<bool> classify_cylinder_rim_root(const Model &source,
                                               const Face &face,
                                               const SurfaceDomain &box,
                                               const Curve &conic,
                                               const std::array<double, 2> &bracket,
                                               ClipWork &work,
                                               size_t &conic_work)
{
  const Surface &cylinder = *surface(source, face.surface);
  if (cylinder.kind != SurfaceKind::Cylinder || conic.kind != CurveKind::Conic) {
    return {};
  }
  work.visit(6);
  const auto domain = detail::exact_cylinder_height_domain(source, face);
  if (!domain || !(domain->min[0] < box.min[0] && box.max[0] < domain->max[0])) {
    return {};
  }
  for (const bool upper : {false, true}) {
    const double height = (upper ? domain->max : domain->min)[1];
    if (upper ? box.max[1] < height : box.min[1] > height) {
      continue;
    }
    const auto side = detail::conic_cylinder_root_height_sign(
        conic, cylinder, height, bracket, conic_work);
    if (!side || *side == 0) {
      return {};
    }
    if (*side == (upper ? 1 : -1)) {
      return false;
    }
  }
  return true;
}

struct SharedCylinderRimPlane {
  Surface plane;
  double height;
  bool upper;
};

bool owns_exact_planar_rim(const Model &source, Id rim, const Surface &plane, ClipWork &work)
{
  for (const Face &face : source.faces) {
    work.visit();
    const Surface &support = *surface(source, face.surface);
    if (support.kind != SurfaceKind::Plane) {
      continue;
    }
    const auto owns = [&](const auto &loop) {
      return std::any_of(loop.begin(), loop.end(), [&](const Coedge &use) {
        work.visit();
        return use.edge == rim;
      });
    };
    if (!owns(face.outer) && !std::any_of(face.holes.begin(), face.holes.end(), owns)) {
      continue;
    }
    work.visit(3);
    using detail::exact::line_plane_sign;
    Surface directions = plane;
    directions.origin = {};
    if (line_plane_sign(plane, {0, CurveKind::Line, support.origin}, 0) == 0 &&
        line_plane_sign(directions, {0, CurveKind::Line, support.u}, 0) == 0 &&
        line_plane_sign(directions, {0, CurveKind::Line, support.v}, 0) == 0)
    {
      return true;
    }
  }
  return false;
}

std::optional<SharedCylinderRimPlane> shared_cylinder_rim_plane(const Model &source,
                                                                const Face &face,
                                                                const SurfaceDomain &box,
                                                                const Curve &conic,
                                                                ClipWork &work)
{
  const Surface &cylinder = *surface(source, face.surface);
  if (cylinder.kind != SurfaceKind::Cylinder || conic.kind != CurveKind::Conic) {
    return {};
  }
  work.visit(6);
  const auto domain = detail::exact_cylinder_height_domain(source, face);
  if (!domain || !(domain->min[0] < box.min[0] && box.max[0] < domain->max[0])) {
    return {};
  }
  const Surface plane{0, SurfaceKind::Plane, conic.origin, conic.u, conic.v};
  const Surface directions{0, SurfaceKind::Plane, {}, conic.u, conic.v};
  using detail::exact::line_plane_sign;
  if (line_plane_sign(directions, {0, CurveKind::Line, cylinder.u}, 0) != 0 ||
      line_plane_sign(directions, {0, CurveKind::Line, cylinder.v}, 0) != 0)
  {
    return {};
  }
  const Curve axis{0, CurveKind::Line, cylinder.origin, cylinder.w};
  for (const bool upper : {false, true}) {
    const double height = (upper ? domain->max : domain->min)[1];
    if (box.min[1] <= height && height <= box.max[1] &&
        line_plane_sign(plane, axis, height) == 0)
    {
      return SharedCylinderRimPlane{plane, height, upper};
    }
  }
  return {};
}

bool prove_matching_trim_roots(const TrimBorder &border,
                               const Surface &owner,
                               const SurfacePatch &target,
                               const std::array<double, 2> &parameter_bound,
                               const SurfaceDomain &chart_bound,
                               size_t &work,
                               const Curve *owner_profile,
                               const Surface *boundary_plane,
                               SurfaceDomain *proved_target)
{
  const auto [start, end] = std::minmax(border.edge.start, border.edge.end);
  if (parameter_bound[0] < start || end < parameter_bound[1]) {
    return false;
  }
  for (int axis = 0; axis < 2; ++axis) {
    if (chart_bound.min[axis] < target.domain.min[axis] ||
        target.domain.max[axis] < chart_bound.max[axis])
    {
      return false;
    }
  }
  for (double extension : {4., 16., 64.}) {
    if (!work) {
      return false;
    }
    --work;
    const auto expand = [&](double low, double high, double min, double max) {
      const double roundoff = 512 * std::numeric_limits<double>::epsilon() *
                              std::max({1., std::abs(low), std::abs(high)});
      const double margin = std::max(roundoff, (high - low) * extension);
      return SurfaceUV{std::max(min, low - margin), std::min(max, high + margin)};
    };
    const auto parameter = expand(parameter_bound[0], parameter_bound[1], start, end);
    SurfacePatch padded = target;
    for (int axis = 0; axis < 2; ++axis) {
      const auto range = expand(chart_bound.min[axis], chart_bound.max[axis],
                                target.domain.min[axis], target.domain.max[axis]);
      padded.domain.min[axis] = range[0];
      padded.domain.max[axis] = range[1];
    }
    if (detail::prove_common_trim_surface_root(
            border.spatial, border.map, owner, parameter, padded, owner_profile, boundary_plane))
    {
      if (proved_target) {
        *proved_target = padded.domain;
      }
      return true;
    }
  }
  return false;
}
bool exact_cylinder_generator_map(const TrimBorder &rim, const Surface &cylinder, ClipWork &work);

}  // namespace

detail::RegularSurfaceCuts detail::collect_trimmed_quadric_section(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &conic_work)
{
  const std::array<const Face *, 2> faces{face(source, ids[0]), face(source, ids[1])};
  const std::array<const Surface *, 2> supports{
      surface(source, faces[0]->surface), surface(source, faces[1]->surface)};
  const auto charts = options.charts;
  const double tolerance = options.discovery.tolerance.distance;
  ClipWork work{0, 0, options.discovery.max_junction_visits};
  size_t edges_left = options.discovery.max_edges;
  const std::array<FaceTrim, 2> trims{
      prepare_trim(source, *faces[0], *supports[0], &charts[0], edges_left, tolerance, work),
      prepare_trim(source, *faces[1], *supports[1], &charts[1], edges_left, tolerance, work)};
  size_t events_left = options.discovery.max_events;
  std::vector<RegularTrimContact> contacts;
  struct SharedRimRoot {
    const TrimBorder *border;
    int side;
    double parameter;
    CurveSurfaceRootBounds lifted;
    std::array<double, 2> spatial;
    SurfaceDomain opposite;
    bool disjoint;
  };
  std::vector<SharedRimRoot> shared_roots;
  struct RimRoot {
    Id edge;
    int side;
    double height;
    std::array<double, 2> longitude;
    bool inside;
  };
  std::vector<RimRoot> authored_rim_roots;
  struct DeferredRimRoot {
    int opposite_side;
    SharedCylinderRimPlane boundary;
    SurfaceDomain projected_chart;
  };
  std::vector<DeferredRimRoot> deferred_rim_roots;
  std::map<Id, int> generator_owners;
  for (int side = 0; side < 2; ++side) {
    const int other = 1 - side;
    const Surface &owner = *supports[side], &cutter = *supports[other];
    options.charts[side] = expanded_quadric_chart(charts[side], owner.kind);
    auto discovery = options.discovery;
    discovery.max_edges = trims[side].borders.size();
    discovery.max_events = std::max(size_t(1), events_left);
    discovery.max_conic_visits = conic_work;
    const auto canonical = intersect_regular_quadric_boundaries(
        source, ids[side], cutter, discovery, owner.kind == SurfaceKind::Cylinder);
    conic_work -= canonical.conic_visits;
    if (canonical.status != BoundaryPlaneStatus::Resolved) {
      throw std::runtime_error("Quadric rim discovery: " + canonical.message);
    }
    require(canonical.coincident_edges.empty() && canonical.events.size() <= events_left,
            "Quadric rims must have discrete crossings within the event budget");
    events_left -= canonical.events.size();
    std::map<Id, std::vector<const IntersectionEvent *>> events_by_edge;
    std::map<Id, const BoundaryPlaneEdge *> grazing_edges;
    for (const BoundaryPlaneEdge &edge : canonical.edges) {
      if (!edge.tangent_intervals.empty()) {
        grazing_edges.emplace(edge.edge, &edge);
      }
    }
    for (const IntersectionEvent &hit : canonical.events) {
      events_by_edge[hit.attachments.front().edge].push_back(&hit);
    }
    for (const TrimBorder &border : trims[side].borders) {
      auto &hits = events_by_edge[border.edge.id];
      std::sort(hits.begin(), hits.end(), [](const auto *a, const auto *b) {
        return a->attachments.front().parameter < b->attachments.front().parameter;
      });
      const auto grazing = grazing_edges.find(border.edge.id);
      std::optional<std::vector<CurveSurfaceRootBounds>> roots;
      std::optional<std::vector<SpatialQuadricRoot>> native;
      if (grazing == grazing_edges.end()) {
        roots = bound_mapped_quadric_roots(border.map, border.edge, owner, cutter, work.predicates);
        native = bound_spatial_quadric_roots(border.spatial, border.edge, cutter, work.predicates);
      }
      else {
        const Curve &map = border.map;
        work.visit(3);
        require(exact_cylinder_rim_height(border.spatial, map, owner).has_value(),
                "Tangent quadric rim needs an exact constant-height chart");
        roots.emplace();
        native.emplace();
        const BoundaryPlaneEdge &rim = *grazing->second;
        for (size_t i = 0; i < hits.size(); ++i) {
          work.visit();
          const size_t ordered = border.edge.start < border.edge.end ? i : hits.size() - 1 - i;
          const auto interval = rim.tangent_intervals[ordered];
          const double parameter = rim.intersection.parameters[ordered];
          const auto chart = bound_trim_curve(map, interval[0], interval[1], work);
          require(chart && hits[i]->attachments.front().parameter == parameter,
                  "Tangent quadric rim lost its parameter enclosure");
          roots->push_back({interval, {{chart->min.x, map.origin.y}, {chart->max.x, map.origin.y}}});
          native->push_back({interval, parameter});
        }
      }
      require(roots && native && roots->size() == native->size() && roots->size() == hits.size(),
              "Lifted quadric border roots disagree with the original edge");
      for (size_t i = 0; i < roots->size(); ++i) {
        const auto &root = (*roots)[i];
        const auto &bracket = (*native)[i].parameter;
        const double t = hits[i]->attachments.front().parameter;
        const Vec3 position = hits[i]->position;
        require(bracket[0] <= t && t <= bracket[1], "Canonical quadric root left its bracket");
        const bool disjoint = root.parameter[1] < bracket[0] || bracket[1] < root.parameter[0];
        const std::array parameter_bound{std::min(root.parameter[0], bracket[0]),
                                          std::max(root.parameter[1], bracket[1])};
        const auto &attachment_bound = disjoint ? bracket : parameter_bound;
        bool attachment_fits = curve_interval_near_vertex(
            border.spatial, attachment_bound[0], attachment_bound[1], position, tolerance / 16, work);
        if (!attachment_fits && disjoint && border.spatial.kind == CurveKind::Conic && conic_work) {
          // A stretched conic can travel farther than the attachment
          // allowance across a small parameter bracket. Tighten this one
          // already isolated original root without moving its native key.
          Edge interval = border.edge;
          interval.start = bracket[0];
          interval.end = bracket[1];
          const auto refined = intersect_conic_quadric(
              border.spatial, interval, cutter, {tolerance / 64, conic_work, 1});
          if (refined) {
            conic_work -= refined->visited;
            if (refined->intersection.state == EdgePlaneState::Points &&
                refined->conic_brackets.size() == 1)
            {
              const auto &original = refined->conic_brackets.front();
              attachment_fits = curve_interval_near_vertex(border.spatial,
                  std::min(t, original.lower), std::max(t, original.upper),
                  position, tolerance / 16, work);
            }
          }
        }
        require(attachment_fits, "Quadric boundary root exceeds its map allowance");
        // The exact grazing map lies at a fixed chart height. Its degenerate
        // box is enclosed directly by the original, proved-equivalent rim.
        const auto world = grazing != grazing_edges.end() ?
                               bound_trim_curve(border.spatial, bracket[0], bracket[1], work) :
                               bound_surface(source, owner.id, root.chart);
        const auto lifted_box = world ? enclose_quadric_chart(cutter, *world, charts[other]) :
                                        std::nullopt;
        auto other_box = lifted_box;
        require(bool(other_box), "Could not enclose the crossing in the second quadric chart");
        const bool separately_fitted = border.map.kind != CurveKind::Line;
        if (disjoint || separately_fitted) {
          // Overlapping edge parameters do not put a fitted lift and the
          // stored spatial edge at the same location near an opposing rim.
          const auto original = bound_trim_curve(border.spatial, bracket[0], bracket[1], work);
          const auto original_chart = original ? enclose_quadric_chart(cutter, *original, charts[other]) :
                                                 std::nullopt;
          require(bool(original_chart), "Could not enclose the original crossing in the quadric chart");
          for (int axis = 0; axis < 2; ++axis) {
            other_box->min[axis] = std::min(other_box->min[axis], original_chart->min[axis]);
            other_box->max[axis] = std::max(other_box->max[axis], original_chart->max[axis]);
          }
        }
        const auto location = trims[other].classifier.classify_enclosure(
            other_box->min, other_box->max, work.predicates);
        work.visit(location.visited);
        std::optional<bool> inside;
        if (location.status == UVArrangementStatus::Success) {
          inside = location.inside;
        }
        else if (location.status == UVArrangementStatus::Uncertain && !disjoint && !separately_fitted &&
                 grazing == grazing_edges.end())
        {
          inside = classify_cylinder_rim_root(
              source, *faces[other], *other_box, border.spatial, bracket, work, conic_work);
        }
        if (!inside && location.status == UVArrangementStatus::Uncertain &&
            grazing == grazing_edges.end() && owner.kind == SurfaceKind::Cylinder)
        {
          const auto plane = shared_cylinder_rim_plane(
              source, *faces[other], *other_box, border.spatial, work);
          SurfaceDomain projected;
          if (plane &&
              prove_matching_trim_roots(
                  border, owner,
                  {cutter, expanded_quadric_chart(charts[other], cutter.kind)},
                  parameter_bound, *other_box, chart_work, nullptr, &plane->plane, &projected))
          {
            const bool lifted_outside = plane->upper ? lifted_box->min[1] > plane->height :
                                                      lifted_box->max[1] < plane->height;
            if (lifted_outside && owns_exact_planar_rim(source, border.edge.id, plane->plane, work))
            {
              // This crossing of the lifted trim is outside. The exact plane
              // contact can be left with the adjacent caps only if the other
              // original rim also crosses outside this finite curved face.
              deferred_rim_roots.push_back({other, *plane, projected});
              continue;
            }
            throw std::runtime_error("Quadric section requires a shared contact on a common rim plane");
          }
        }
        if (!inside && location.status == UVArrangementStatus::Uncertain &&
            owner.kind == SurfaceKind::Cylinder && cutter.kind == SurfaceKind::Cylinder &&
            grazing == grazing_edges.end() && !hits[i]->vertex &&
            hits[i]->attachments.size() == 1 &&
            (border.spatial.kind == CurveKind::Conic || border.spatial.kind == CurveKind::BSpline ||
             (border.spatial.kind == CurveKind::Line && border.map.kind == CurveKind::Line &&
              border.map.u.x == 0)))
        {
          shared_roots.push_back({&border, side, t, root, bracket, *other_box, disjoint});
          continue;
        }
        require(inside.has_value(), "Could not separate the crossing from the opposite trim");
        if (!disjoint && grazing == grazing_edges.end() &&
            owner.kind == SurfaceKind::Cylinder && border.spatial.kind == CurveKind::Conic &&
            border.map.kind == CurveKind::Line)
        {
          work.visit();
          if (const auto height = exact_cylinder_rim_height(border.spatial, border.map, owner)) {
            authored_rim_roots.push_back(
                {border.edge.id, side, *height, {root.chart.min[0], root.chart.max[0]}, *inside});
          }
        }
        if (!*inside) {
          // The classifier sees both enclosures for a fitted or shifted root.
          // An outside result rules out either crossing of this finite face.
          continue;
        }
        if (disjoint) {
          // The stored root is tightly enclosed above. A retained root may
          // move within the fitting tolerance when lifted to its chart if
          // the complete continuation still proves uniqueness.
          const auto transition = bound_trim_curve(
              border.spatial, parameter_bound[0], parameter_bound[1], work);
          require(bool(transition), "Could not bound the transported quadric root");
          std::array<long double, 3> movement;
          for (int axis = 0; axis < 3; ++axis) {
            movement[axis] = std::max((long double)position[axis] - transition->min[axis],
                                      (long double)transition->max[axis] - position[axis]);
          }
          require(std::nextafter(std::hypot(movement[0], movement[1], movement[2]), HUGE_VALL) <=
                      tolerance,
                  "Transported quadric root exceeds the fitting tolerance");
          if (!prove_matching_trim_roots(border, owner,
                                         {cutter, expanded_quadric_chart(charts[other], cutter.kind)},
                                         parameter_bound, *other_box, chart_work))
          {
            throw std::runtime_error("Quadric boundary root disagrees with its mapped carrier on edge " +
                                     std::to_string(border.edge.id));
          }
        }
        const auto opposite_point = enclose_quadric_chart(
            cutter, {position, position}, charts[other]);
        require(bool(opposite_point), "Could not represent the crossing on the second quadric");
        const Vec3 uv = evaluate(border.map, t);
        RegularTrimContact point;
        point.event = *hits[i];
        if (grazing != grazing_edges.end()) {
          point.grazing_rim_side = side;
        }
        point.enclosure[side] = root.chart;
        point.enclosure[other] = *other_box;
        point.maps[side] = {uv.x, uv.y};
        point.maps[other] = chart_midpoint(*opposite_point);
        if (disjoint) {
          auto &fit_maps = point.fit_maps.emplace();
          const Vec3 lifted = evaluate(
              border.map, std::midpoint(root.parameter[0], root.parameter[1]));
          fit_maps[side] = {lifted.x, lifted.y};
          fit_maps[other] = chart_midpoint(*lifted_box);
        }
        if (owner.kind == SurfaceKind::Cylinder && border.spatial.kind == CurveKind::Line &&
            border.map.kind == CurveKind::Line && border.map.u.x == 0 && !point.event.vertex)
        {
          generator_owners.emplace(border.edge.id, side);
        }
        contacts.push_back(std::move(point));
      }
    }
  }
  // Two original rims can supply one transverse junction. Match their
  // independently lifted roots to the common plane and both wall supports.
  const auto common_contact = [&](const SharedRimRoot &opposing, const SharedRimRoot &conic)
      -> std::optional<RegularTrimContact> {
    if (opposing.side == conic.side || conic.border->spatial.kind != CurveKind::Conic ||
        conic.disjoint || conic.border->map.kind != CurveKind::Line)
    {
      return {};
    }
    const Surface &conic_owner = *supports[conic.side], &border_owner = *supports[opposing.side];
    const TrimBorder &rim = *conic.border, &border = *opposing.border;
    const auto height = exact_cylinder_rim_height(rim.spatial, rim.map, conic_owner);
    if (!height || *height < opposing.opposite.min[1] || opposing.opposite.max[1] < *height) {
      return {};
    }
    const Surface plane{0, SurfaceKind::Plane, rim.spatial.origin, rim.spatial.u, rim.spatial.v};
    std::optional<IntersectionEvent> event;
    SurfaceDomain lifted;
    if (border.spatial.kind == CurveKind::Line) {
      if (opposing.disjoint || !exact_cylinder_generator_map(border, border_owner, work)) {
        return {};
      }
      auto roots = saved_planar_rim_conic_contacts(
          source, border.edge.id, rim.edge.id, {tolerance}, work.predicates);
      if (!roots) {
        return {};
      }
      // Both wall queries isolate their own root. Only a shared carrier
      // witness in both brackets identifies one native boundary junction.
      for (auto &root : *roots) {
        work.visit();
        const double line_t = root.attachments.front().parameter;
        const double conic_t = root.attachments.back().parameter;
        if (opposing.spatial[0] <= line_t && line_t <= opposing.spatial[1] &&
            conic.spatial[0] <= conic_t && conic_t <= conic.spatial[1])
        {
          if (event) {
            return {};
          }
          event = std::move(root);
        }
      }
      lifted = opposing.opposite;
    }
    else {
      if (!owns_exact_planar_rim(source, rim.edge.id, plane, work) ||
          !owns_exact_planar_rim(source, border.edge.id, plane, work))
      {
        return {};
      }
      auto roots = planar_spline_conic_crossings(
          border.spatial, border.edge, rim.spatial, rim.edge, plane, tolerance, chart_work);
      if (!roots) {
        return {};
      }
      const auto pick = std::ranges::find_if(*roots, [&](const PlanarSplineConicContact &root) {
        work.visit();
        const double t = root.event.attachments.back().parameter;
        return root.event.attachments.front().parameter == opposing.parameter &&
               conic.spatial[0] <= t && t <= conic.spatial[1];
      });
      if (pick == roots->end()) {
        return {};
      }
      const SurfacePatch target{conic_owner, options.charts[conic.side]};
      const std::array parameters{std::min(opposing.spatial[0], opposing.lifted.parameter[0]),
                                  std::max(opposing.spatial[1], opposing.lifted.parameter[1])};
      if (!prove_matching_trim_roots(border, border_owner, target, parameters, opposing.opposite,
                                     chart_work, nullptr, nullptr, &lifted))
      {
        return {};
      }
      event = std::move(pick->event);
    }
    if (!event) {
      return {};
    }
    RegularTrimContact contact;
    contact.event = std::move(*event);
    contact.enclosure[opposing.side] = opposing.lifted.chart;
    contact.enclosure[conic.side] = lifted;
    for (int side = 0; side < 2; ++side) {
      const SurfaceDomain &native = side == conic.side ? conic.lifted.chart : conic.opposite;
      SurfaceDomain &box = contact.enclosure[side];
      for (int axis = 0; axis < 2; ++axis) {
        const double low = std::min(box.min[axis], native.min[axis]);
        const double high = std::max(box.max[axis], native.max[axis]);
        const double padding = std::max(
            4 * (high - low), 512 * std::numeric_limits<double>::epsilon() *
                                  std::max({1., std::abs(low), std::abs(high)}));
        box.min[axis] = std::nextafter(low - padding, -INFINITY);
        box.max[axis] = std::nextafter(high + padding, INFINITY);
        if (box.min[axis] <= options.charts[side].min[axis] ||
            options.charts[side].max[axis] <= box.max[axis])
        {
          return {};
        }
      }
    }
    if (!chart_work) {
      return {};
    }
    --chart_work;
    const auto join = bound_surface_junction(
        std::array{SurfacePatch{*supports[0], contact.enclosure[0]},
                   SurfacePatch{*supports[1], contact.enclosure[1]}}, plane);
    if (!join || !(join->radius + length(join->position - contact.event.position) <= tolerance / 16)) {
      return {};
    }
    const Vec3 border_uv = evaluate(border.map, contact.event.attachments.front().parameter);
    const Vec3 conic_uv = evaluate(rim.map, contact.event.attachments.back().parameter);
    contact.maps[opposing.side] = {border_uv.x, border_uv.y};
    contact.maps[conic.side] = {conic_uv.x, conic_uv.y};
    contact.common_rim_contact = true;
    return contact;
  };
  std::vector<bool> paired(shared_roots.size());
  for (size_t i = 0; i < shared_roots.size(); ++i) {
    const SharedRimRoot &opposing = shared_roots[i];
    if (opposing.border->spatial.kind == CurveKind::Conic) {
      continue;
    }
    std::optional<size_t> partner;
    std::optional<RegularTrimContact> junction;
    for (size_t j = 0; j < shared_roots.size(); ++j) {
      work.visit();
      if (auto contact = common_contact(opposing, shared_roots[j])) {
        require(!partner && !paired[j], "Shared quadric rim needs a unique reciprocal crossing");
        partner = j;
        junction = std::move(contact);
      }
    }
    require(bool(junction), "Could not separate the crossing from the opposite trim");
    paired[*partner] = paired[i] = true;
    contacts.push_back(std::move(*junction));
  }
  require(std::ranges::all_of(paired, [](bool value) { return value; }),
          "Could not separate the crossing from the opposite trim");
  std::set<const RimRoot *> matched_rim_roots;
  for (const DeferredRimRoot &deferred : deferred_rim_roots) {
    const RimRoot *match = nullptr;
    const double low = deferred.projected_chart.min[0], high = deferred.projected_chart.max[0];
    for (const RimRoot &rim : authored_rim_roots) {
      work.visit();
      if (rim.side != deferred.opposite_side || rim.height != deferred.boundary.height ||
          rim.longitude[1] < low || high < rim.longitude[0])
      {
        continue;
      }
      require(!match && low < rim.longitude[0] && rim.longitude[1] < high && !rim.inside,
              "Quadric section could not exclude both sides of a common rim contact");
      match = &rim;
    }
    require(match && matched_rim_roots.insert(match).second &&
                owns_exact_planar_rim(source, match->edge, deferred.boundary.plane, work),
            "Quadric section lacks a unique opposite root on the common rim");
  }
  if (contacts.empty()) {
    const auto separated = certify_surface_patch_coverage(
        {SurfacePatch{*supports[0], charts[0]}, SurfacePatch{*supports[1], charts[1]}},
        {}, {chart_work, std::min<size_t>(16000000, chart_work * 512), 64});
    chart_work -= std::min(chart_work, separated.visited);
    if (separated.status == SurfacePatchCoverageStatus::Complete) {
      return {};
    }
  }
  auto result = collect_trimmed_regular_branches(
      source, ids, options, contacts, {&trims[0].classifier, &trims[1].classifier},
      chart_work, fitting_work, work.predicates);
  if (!result && contacts.empty()) {
    // A finite contour can close wholly within both chart interiors.
    result = collect_surface_contours(source, ids, options, chart_work, fitting_work, &charts);
  }
  if (!result) {
    throw std::runtime_error("Could not prove the complete trimmed quadric section " +
                             std::to_string(ids[0]) + " " + std::to_string(ids[1]) +
                             " contacts " + std::to_string(contacts.size()));
  }
  if (!generator_owners.empty()) {
    // The other incident cylinder chart may have used the rectangular
    // solver. Both searches start from the same isolated native line root.
    std::set<Id> seams;
    for (const Face &neighbor : source.faces) {
      work.visit();
      const auto collect = [&](const std::vector<Coedge> &loop) {
        for (const Coedge &use : loop) {
          work.visit();
          const auto owner = generator_owners.find(use.edge);
          if (owner != generator_owners.end() && neighbor.id != ids[owner->second] &&
              neighbor.surface == supports[owner->second]->id)
          {
            seams.insert(use.edge);
          }
        }
      };
      if (neighbor.surface == supports[0]->id || neighbor.surface == supports[1]->id) {
        collect(neighbor.outer);
        for (const auto &hole : neighbor.holes) {
          collect(hole);
        }
      }
    }
    for (const IntersectionEvent &event : result->events) {
      for (const EdgeIntersectionParameter &hit : event.attachments) {
        work.visit();
        if (seams.contains(hit.edge)) {
          const int side = generator_owners.at(hit.edge);
          result->rims.push_back({event.id, hit.edge, ids[side], supports[1 - side]->id, hit.parameter});
        }
      }
    }
  }
  result->junction_visits = options.discovery.max_junction_visits - work.predicates;
  return std::move(*result);
}

namespace {

bool exact_cylinder_generator_map(const TrimBorder &rim, const Surface &cylinder, ClipWork &work)
{
  if (cylinder.kind != SurfaceKind::Cylinder || rim.spatial.kind != CurveKind::Line ||
      rim.map.kind != CurveKind::Line || rim.map.u.x != 0 || rim.map.u.y == 0)
  {
    return false;
  }
  work.visit();
  const Curve radial{0, CurveKind::Conic, {}, cylinder.u, cylinder.v};
  const auto phase = detail::native_endpoint_jet(radial, rim.map.origin.x, 1);
  const auto generator = phase ? detail::cylinder_chart_generator(
                                     cylinder, phase->offset, rim.map.origin.y, rim.map.u.y) :
                                 std::nullopt;
  if (!generator) {
    return false;
  }
  for (int axis = 0; axis < 3; ++axis) {
    work.visit();
    auto origin = generator->origin[axis], direction = generator->direction[axis];
    if (!detail::exact::accumulate_scaled(origin, {rim.spatial.origin[axis]}, -1) ||
        !detail::exact::accumulate_scaled(direction, {rim.spatial.u[axis]}, -1) ||
        origin.back() != 0 || direction.back() != 0)
    {
      return false;
    }
  }
  return true;
}

/** A saved straight spline rim and its chart lift can differ along the
 * cylinder axis after rounding. Require the same exact root parameter and
 * the same represented position before publishing one event on both rims. */
std::optional<detail::RegularTrimContact> shared_spline_cylinder_rim(
    const Surface &spline,
    const Surface &cylinder,
    const TrimBorder &border,
    const FaceTrim &wall,
    int spline_side,
    const CurveSurfaceRootBounds &root,
    std::array<double, 2> spatial_root,
    const SurfaceDomain &spline_box,
    const SurfaceDomain &wall_box,
    double tolerance,
    ClipWork &work)
{
  if (cylinder.kind != SurfaceKind::Cylinder || border.map.kind != CurveKind::Line) {
    return {};
  }
  work.visit();
  const bool normalized = border.spatial.kind != CurveKind::Line;
  const auto spatial = normalized ? detail::affine_spline_carrier(border.spatial) :
                                    std::optional(border.spatial);
  if (!spatial) {
    return {};
  }
  Edge interval = border.edge;
  Curve map = border.map;
  if (normalized) {
    const auto &knots = border.spatial.spline->knots;
    const double low = knots[1], high = knots[2];
    map.origin = evaluate(border.map, low);
    map.u = evaluate(border.map, high) - map.origin;
    for (int axis = 0; axis < 2; ++axis) {
      if (product_sum_sign(
              {{border.map.origin[axis]}, {border.map.u[axis], low}, {-map.origin[axis]}}) != 0 ||
          product_sum_sign(
              {{border.map.u[axis], high}, {-border.map.u[axis], low}, {-map.u[axis]}}) != 0)
      {
        return {};
      }
    }
    interval.start = 0;
    interval.end = 1;
  }
  const auto lifted = detail::exact_affine_spline_rim_lift(spline, map);
  if (!lifted) {
    return {};
  }
  const auto in_bracket = [](const Expansion &numerator, const Expansion &denominator,
                             double low, double high, bool strict = false) {
    auto a = numerator, b = numerator;
    if (!detail::exact::accumulate_scaled(a, denominator, -low) ||
        !detail::exact::accumulate_scaled(b, denominator, -high))
    {
      return false;
    }
    const double sign = denominator.back() > 0 ? 1 : -1;
    return strict ? a.back() * sign > 0 && b.back() * sign < 0 :
                    a.back() * sign >= 0 && b.back() * sign <= 0;
  };
  std::optional<detail::RegularTrimContact> contact;
  for (const TrimBorder &rim : wall.borders) {
    work.visit();
    if (!exact_cylinder_generator_map(rim, cylinder, work)) {
      continue;
    }
    const auto chart = detail::certify_straight_trim_crossing(
        *lifted, interval, rim.spatial, rim.edge, tolerance);
    const auto saved = detail::certify_straight_trim_crossing(
        *spatial, interval, rim.spatial, rim.edge, tolerance);
    if (!chart || !chart->exact_position || !saved || chart->position != saved->position ||
        !detail::same_straight_trim_parameter(*chart, *saved))
    {
      continue;
    }
    const auto native = normalized ?
        detail::affine_spline_crossing_parameter(*border.spatial.spline, *saved, 0) :
        std::optional(saved->numerators[0]);
    const auto [start, end] = std::minmax(border.edge.start, border.edge.end);
    if (!native || !in_bracket(*native, saved->denominator, start, end, true) ||
        !in_bracket(*native, saved->denominator, spatial_root[0], spatial_root[1]) ||
        !in_bracket(*native, saved->denominator, root.parameter[0], root.parameter[1]))
    {
      continue;
    }
    const auto first = detail::exact::rounded_ratio(*native, saved->denominator);
    const auto second = detail::exact_line_point_parameter(
        rim.spatial, rim.edge, chart->position, tolerance);
    if (!first || !second) {
      continue;
    }
    detail::RegularTrimContact point;
    point.enclosure[spline_side] = spline_box;
    point.enclosure[1 - spline_side] = wall_box;
    const std::array<const Curve *, 2> maps{&map, &rim.map};
    bool matches = true;
    for (int side = 0; side < 2 && matches; ++side) {
      const int owner = side == 0 ? spline_side : 1 - spline_side;
      auto &box = point.enclosure[owner];
      for (int axis = 0; axis < 2; ++axis) {
        Expansion numerator;
        const auto &denominator = chart->denominator;
        work.visit();
        if (!detail::exact::accumulate_scaled(numerator, denominator, maps[side]->origin[axis]) ||
            !detail::exact::accumulate_scaled(
                numerator, chart->numerators[side], maps[side]->u[axis]))
        {
          matches = false;
          break;
        }
        const auto value = detail::exact::rounded_ratio(numerator, denominator);
        if (!value) {
          matches = false;
          break;
        }
        const double roundoff = 256 * std::numeric_limits<double>::epsilon() *
                                std::max({1., std::abs(*value), std::abs(box.min[axis]),
                                          std::abs(box.max[axis])});
        if (*value < box.min[axis] - roundoff || *value > box.max[axis] + roundoff) {
          matches = false;
          break;
        }
        point.maps[owner][axis] = *value;
        box.min[axis] = std::min(box.min[axis], *value);
        box.max[axis] = std::max(box.max[axis], *value);
      }
    }
    if (!matches) {
      continue;
    }
    if (contact) {
      return {};
    }
    point.event = {0, chart->position,
                   {{border.edge.id, *first}, {rim.edge.id, second->parameter, second->rounded}}};
    point.common_rim_contact = true;
    contact = std::move(point);
  }
  return contact;
}

}  // namespace

detail::RegularSurfaceCuts detail::collect_trimmed_spline_quadric_section(
    const Model &source,
    const std::array<Id, 2> &ids,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work)
{
  const int spline_side = surface(source, face(source, ids[0])->surface)->kind ==
                                  SurfaceKind::BSpline ?
                              0 : 1;
  const int quadric_side = 1 - spline_side;
  const Face &spline_face = *face(source, ids[spline_side]);
  const Face &quadric_face = *face(source, ids[quadric_side]);
  const Surface &spline = *surface(source, spline_face.surface);
  const Surface &quadric = *surface(source, quadric_face.surface);
  const SurfaceDomain spline_domain = options.charts[spline_side];
  const SurfaceDomain quadric_domain = options.charts[quadric_side];
  const Curve *profile = nullptr;
  if (quadric.kind == SurfaceKind::Cone) {
    profile = curve(source, quadric.curve);
    require(profile && profile->kind == CurveKind::Conic && quadric_domain.max[1] < 1,
            "Spline/cone section requires an elliptic profile and a chart clear of the apex");
  }
  const auto inverse_chart = [&](const SurfaceBounds &bounds) {
    return profile ? enclose_cone_chart(quadric, *profile, bounds, quadric_domain) :
                     enclose_quadric_chart(quadric, bounds, quadric_domain);
  };
  const double tolerance = options.discovery.tolerance.distance;
  ClipWork work{0, 0, options.discovery.max_junction_visits};
  size_t edges_left = options.discovery.max_edges;
  const FaceTrim spline_trim = prepare_trim(
      source, spline_face, spline, &spline_domain, edges_left, tolerance, work);
  const FaceTrim quadric_trim = prepare_trim(
      source, quadric_face, quadric, &quadric_domain, edges_left, tolerance, work);
  const auto expanded_spline = expand_spline_trim_chart(
      spline_face, spline_trim, spline_domain, work);
  require(bool(expanded_spline), "Could not enclose the spline trim for the quadric cut");
  options.charts[spline_side] = *expanded_spline;
  options.charts[quadric_side] = expanded_quadric_chart(quadric_domain, quadric.kind);

  std::vector<RegularTrimContact> contacts;
  std::map<std::pair<Id, double>, bool> seam_roots;
  const auto contact = [&](IntersectionEvent event,
                           const SurfaceDomain &roof_box,
                           const SurfaceDomain &wall_box,
                           const SurfaceUV &roof_uv,
                           const SurfaceUV &wall_uv) {
    require(contacts.size() < options.discovery.max_events,
            "Spline/quadric section exhausted its contact budget");
    RegularTrimContact point;
    point.event = std::move(event);
    point.enclosure[spline_side] = roof_box;
    point.enclosure[quadric_side] = wall_box;
    point.maps[spline_side] = roof_uv;
    point.maps[quadric_side] = wall_uv;
    contacts.push_back(std::move(point));
  };
  for (const TrimBorder &border : spline_trim.borders) {
    const auto roots = bound_mapped_quadric_roots(
        border.map, border.edge, spline, quadric, work.predicates, profile);
    const auto native = bound_spatial_quadric_roots(
        border.spatial, border.edge, quadric, work.predicates, profile);
    require(roots && native && roots->size() == native->size(),
            "Spline/quadric border roots disagree with the original edge");
    for (size_t i = 0; i < roots->size(); ++i) {
      const auto &root = (*roots)[i];
      const auto &bracket = (*native)[i].parameter;
      const double t = (*native)[i].representative;
      const Vec3 position = evaluate(border.spatial, t);
      const std::array parameter_bound{std::min(root.parameter[0], bracket[0]),
                                        std::max(root.parameter[1], bracket[1])};
      require(curve_interval_near_vertex(border.spatial,
                                         parameter_bound[0], parameter_bound[1],
                                         position, tolerance / 16, work),
              "Spline/quadric crossing could not reuse its original edge attachment");
      SurfaceDomain roof_box = root.chart;
      for (int axis = 0; axis < 2; ++axis) {
        roof_box.min[axis] = std::max(roof_box.min[axis], spline_domain.min[axis]);
        roof_box.max[axis] = std::min(roof_box.max[axis], spline_domain.max[axis]);
      }
      work.visit(spline.spline->poles.size());
      const auto world = bound_surface(*spline.spline, roof_box);
      auto wall_box = world ? inverse_chart(*world) : std::nullopt;
      require(bool(wall_box), "Could not enclose the crossing in the quadric chart");
      if (root.parameter[1] < bracket[0] || bracket[1] < root.parameter[0]) {
        const auto original = bound_trim_curve(border.spatial, bracket[0], bracket[1], work);
        const auto original_chart = original ? inverse_chart(*original) : std::nullopt;
        require(bool(original_chart), "Could not enclose the original crossing in the quadric chart");
        for (int axis = 0; axis < 2; ++axis) {
          wall_box->min[axis] = std::min(wall_box->min[axis], original_chart->min[axis]);
          wall_box->max[axis] = std::max(wall_box->max[axis], original_chart->max[axis]);
        }
        require(prove_matching_trim_roots(border, spline, {quadric, quadric_domain, profile},
                                          parameter_bound, *wall_box, chart_work),
                "Original and lifted spline borders do not have a proved common root");
      }
      const auto location = quadric_trim.classifier.classify_enclosure(
          wall_box->min, wall_box->max, work.predicates);
      work.visit(location.visited);
      if (location.status == UVArrangementStatus::Uncertain) {
        auto shared = shared_spline_cylinder_rim(spline, quadric, border, quadric_trim,
                                                spline_side, root, bracket, roof_box, *wall_box,
                                                tolerance, work);
        if (shared) {
          const auto &wall_hit = shared->event.attachments.back();
          require(contacts.size() < options.discovery.max_events &&
                      seam_roots.try_emplace({wall_hit.edge, wall_hit.parameter}, false).second,
                  "Spline/cylinder junction has ambiguous native trim ownership");
          contacts.push_back(std::move(*shared));
          continue;
        }
      }
      require(location.status == UVArrangementStatus::Success,
              "Could not separate the crossing from the opposite trim");
      if (location.inside) {
        // Both spline faces must use the same quadric coordinates for a
        // crossing on their shared edge. The stored attachment is identical;
        // the independent spline chart enclosures can round differently.
        const auto wall_point = inverse_chart({position, position});
        require(bool(wall_point), "Could not map the shared crossing to the quadric chart");
        const Vec3 uv = evaluate(border.map, t);
        contact({0, position, {{border.edge.id, t}}},
                roof_box,
                *wall_box,
                {uv.x, uv.y},
                chart_midpoint(*wall_point));
      }
    }
  }

  // Both quadric charts use the same spatial rim as their attachment
  // authority. Independently solve the lifted UV trim to prove ownership.
  const SurfacePatch target{spline, *expanded_spline};
  const SurfacePatch owner_chart{quadric, {}, profile};
  const auto refine = [&](const Curve &curve, const SurfacePatch *owner,
                          CurveSurfaceRootBounds root, bool continued) {
    for (int i = 0; i < 8 && chart_work; ++i) {
      --chart_work;
      const auto proof = bound_trim_surface_patch(
          curve, root.parameter, {spline, root.chart, nullptr, nullptr, continued}, owner);
      if (proof.status != SurfacePatchStatus::UniqueRoot) {
        break;
      }
      root = {{proof.enclosure[0].min[0], proof.enclosure[0].max[0]}, proof.enclosure[1]};
    }
    return root;
  };
  for (const TrimBorder &border : quadric_trim.borders) {
    const auto [start, end] = std::minmax(border.edge.start, border.edge.end);
    const auto first_seam = seam_roots.lower_bound({border.edge.id, -INFINITY});
    SurfacePatch proof_target = target;
    if (first_seam != seam_roots.end() && first_seam->first.first == border.edge.id) {
      // The exact anchor can be on an outer knot. Prove both complete root
      // inventories on the same continued spans, then use the original trim.
      pad_spline_boundary_for_roots(proof_target);
    }
    auto lifted = bound_quadric_trim_spline_roots(
        border.map, {start, end}, quadric, proof_target, chart_work, profile);
    auto spatial = bound_curve_surface_roots(
        border.spatial, {start, end}, proof_target, chart_work);
    if ((!lifted || !spatial || lifted->size() != spatial->size()) &&
        !proof_target.continue_boundary_spans && exact_cylinder_generator_map(border, quadric, work) &&
        pad_spline_boundary_for_roots(proof_target))
    {
      lifted = bound_quadric_trim_spline_roots(
          border.map, {start, end}, quadric, proof_target, chart_work, profile);
      spatial = bound_curve_surface_roots(
          border.spatial, {start, end}, proof_target, chart_work);
    }
    require(lifted && spatial && lifted->size() == spatial->size(),
            "Could not match the lifted quadric trim to its original edge");
    for (size_t i = 0; i < lifted->size(); ++i) {
      const auto &bracket = (*lifted)[i].parameter;
      const auto &original = (*spatial)[i].parameter;
      const auto root = refine(
          border.map, &owner_chart, (*lifted)[i], proof_target.continue_boundary_spans);
      const auto rim = refine(
          border.spatial, nullptr, (*spatial)[i], proof_target.continue_boundary_spans);
      SurfaceDomain roof_box = root.chart;
      bool overlaps = bracket[0] <= original[1] && original[0] <= bracket[1];
      for (int axis = 0; axis < 2; ++axis) {
        overlaps &= roof_box.min[axis] <= rim.chart.max[axis] &&
                    rim.chart.min[axis] <= roof_box.max[axis];
        roof_box.min[axis] = std::min(roof_box.min[axis], rim.chart.min[axis]);
        roof_box.max[axis] = std::max(roof_box.max[axis], rim.chart.max[axis]);
      }
      const double t = std::midpoint(rim.parameter[0], rim.parameter[1]);
      const Vec3 position = evaluate(border.spatial, t);
      const std::array parameter_bound{std::min(rim.parameter[0], root.parameter[0]),
                                        std::max(rim.parameter[1], root.parameter[1])};
      require(start < t && t < end &&
                  curve_interval_near_vertex(border.spatial,
                                             parameter_bound[0], parameter_bound[1],
                                             position, tolerance / 16, work),
              "Quadric rim crossing could not be represented on its original edge");
      require(overlaps || prove_matching_trim_roots(border, quadric, proof_target,
                                                     parameter_bound, roof_box, chart_work, profile),
              "Original and lifted quadric borders do not have a proved common root");
      const double paired_low = std::max(root.parameter[0], rim.parameter[0]);
      const double paired_high = std::min(root.parameter[1], rim.parameter[1]);
      const auto paired = seam_roots.lower_bound({border.edge.id, paired_low});
      if (paired != seam_roots.end() && paired->first.first == border.edge.id &&
          paired->first.second <= paired_high)
      {
        const auto next = std::next(paired);
        require(!paired->second &&
                    (next == seam_roots.end() || next->first.first != border.edge.id ||
                     next->first.second > paired_high),
                "Spline/cylinder junction did not isolate one reciprocal rim root");
        paired->second = true;
        continue;
      }
      if (!crossing_inside_trim(spline_trim, roof_box, work)) {
        continue;
      }
      const auto bounds = bound_trim_curve(border.map, root.parameter[0], root.parameter[1], work);
      require(bool(bounds), "Could not enclose the original quadric trim crossing");
      const SurfaceDomain wall_box{{bounds->min.x, bounds->min.y},
                                   {bounds->max.x, bounds->max.y}};
      const Vec3 uv = evaluate(border.map, t);
      // Reuse the chart coordinates from the original spatial rim solve.
      // Independently lifted maps on either side of a seam can round differently.
      contact({0, position, {{border.edge.id, t}}},
              roof_box,
              wall_box,
              chart_midpoint(rim.chart),
              {uv.x, uv.y});
    }
  }
  require(std::ranges::all_of(seam_roots, [](const auto &root) { return root.second; }),
          "Spline/cylinder junction lacks a reciprocal rim root");
  auto result = collect_trimmed_regular_branches(source,
                                               ids,
                                               options,
                                               contacts,
                                               {spline_side == 0 ? &spline_trim.classifier :
                                                                   &quadric_trim.classifier,
                                                spline_side == 1 ? &spline_trim.classifier :
                                                                   &quadric_trim.classifier},
                                               chart_work,
                                               fitting_work,
                                               work.predicates);
  require(bool(result), "Could not prove a complete open spline/quadric section");
  result->junction_visits = options.discovery.max_junction_visits - work.predicates;
  return std::move(*result);
}

std::optional<detail::NativeProjectedPlaneTrim> detail::prepare_projected_plane_trim(
    const Model &source, const Face &face, const Surface &support, double tolerance, size_t &work)
{
  if (support.kind != SurfaceKind::Plane || !work) {
    return {};
  }
  ClipWork remaining{0, 0, work};
  std::optional<NativeProjectedPlaneTrim> result;
  try {
    size_t edges = 131072;
    auto trim = prepare_trim(source, face, support, nullptr, edges, tolerance, remaining, true);
    if (trim.projection) {
      result = NativeProjectedPlaneTrim{
          {trim.projection->axis(0), trim.projection->axis(1)}, std::move(trim.classifier)};
    }
  }
  catch (const std::runtime_error &) {
    // Keep the conservative projected bounds when a finite trim is unavailable.
  }
  work = remaining.predicates;
  return result;
}

detail::SplinePlaneFaceCuts detail::collect_spline_plane_face_cuts(
    const Model &source, Id spline_face, Id plane_face, const SurfaceDomain &source_chart,
    BoundaryPlaneOptions options, size_t max_verification_visits, size_t max_cuts,
    size_t *remaining_surface_boxes, size_t max_fit_segments,
    const std::set<Id> *coplanar_edges, bool allow_rounded_plane_projection)
{
  const auto *spline = face(source,spline_face);
  const auto *flat = face(source,plane_face);
  const auto *support = spline ? surface(source,spline->surface) : nullptr;
  const auto *plane = flat ? surface(source,flat->surface) : nullptr;
  const double tolerance = options.tolerance.distance;
  require(support && support->kind == SurfaceKind::BSpline && plane &&
              plane->kind == SurfaceKind::Plane && std::isfinite(tolerance) && tolerance > 0 &&
              options.max_edges && options.max_edges <= 131072 &&
              options.max_events && options.max_events <= 1000000 &&
              options.max_junction_visits && options.max_junction_visits <= 16777216 &&
              max_cuts <= 131072,
          "Invalid plane/spline face pair or clipping policy");
  SurfaceDomain chart = source_chart;
  auto sections = build_spline_plane_section_curves(*support,chart,*plane,
      {0,options.max_spline_visits,options.max_spline_coefficient_updates},tolerance,
      max_verification_visits);
  size_t separation_visits = 0;
  if (sections.discovery.status == SplinePlaneStatus::Unresolved &&
      sections.discovery.visited < options.max_spline_visits &&
      sections.discovery.coefficient_updates < options.max_spline_coefficient_updates &&
      sections.verification_visits < max_verification_visits)
  {
    // A chart can continue well past its trim, including to a collapsed
    // boundary unrelated to this face. Retry exact section discovery only
    // within a proved box containing the entire trimmed face.
    const size_t allowance = std::min(options.max_junction_visits / 8, size_t(16384));
    ClipWork trim_work{0, 0, allowance};
    try {
      size_t edges = options.max_edges;
      const auto trim = prepare_trim(source, *spline, *support, &chart, edges, tolerance, trim_work);
      const auto occupied = expand_spline_trim_chart(*spline, trim, chart, trim_work);
      if (occupied && (occupied->min != chart.min || occupied->max != chart.max)) {
        const auto visits = std::min((options.max_spline_visits - sections.discovery.visited) / 4,
                                     size_t(4096));
        const auto coefficients = std::min(
            (options.max_spline_coefficient_updates - sections.discovery.coefficient_updates) / 4,
            size_t(65536));
        const auto verification = std::min(
            (max_verification_visits - sections.verification_visits) / 4, size_t(32768));
        if (visits && coefficients && verification) {
          auto restricted = build_spline_plane_section_curves(
              *support, *occupied, *plane, {0, visits, coefficients}, tolerance, verification);
          restricted.discovery.visited += sections.discovery.visited;
          restricted.discovery.coefficient_updates += sections.discovery.coefficient_updates;
          restricted.verification_visits += sections.verification_visits;
          if (restricted.discovery.status == SplinePlaneStatus::Complete) {
            chart = *occupied;
            sections = std::move(restricted);
          }
          else {
            sections.discovery.visited = restricted.discovery.visited;
            sections.discovery.coefficient_updates = restricted.discovery.coefficient_updates;
            sections.verification_visits = restricted.verification_visits;
          }
        }
      }
    }
    catch (const std::runtime_error &) {
      // Leave the original section diagnostic available to the other proofs.
    }
    separation_visits = allowance - trim_work.predicates;
    options.max_junction_visits -= separation_visits;
  }
  const auto separated_result = [&]() {
    SplinePlaneFaceCuts result;
    result.spline_visits = sections.discovery.visited;
    result.spline_coefficient_updates = sections.discovery.coefficient_updates;
    result.junction_visits = separation_visits;
    result.verification_visits = sections.verification_visits;
    return result;
  };
  if (sections.discovery.status != SplinePlaneStatus::InvalidInput &&
      sections.discovery.state != SplinePlaneSectionState::Separated)
  {
    const size_t allowance = std::min(options.max_junction_visits / 8, size_t(16384));
    size_t work = allowance;
    const bool misses = planar_trim_misses_spline_support_contact(
        source, *support, *flat, *plane, tolerance, work);
    separation_visits += allowance - work;
    options.max_junction_visits -= allowance - work;
    if (misses) {
      return separated_result();
    }
  }
  bool point_contact_attempted = false;
  const auto boundary_point_contact = [&]() {
    if (point_contact_attempted || options.max_junction_visits < 64) {
      return false;
    }
    point_contact_attempted = true;
    size_t work = std::min(options.max_junction_visits / 4, size_t(131072));
    const size_t allowance = work;
    const bool point_contact = spline_plane_meets_only_at_boundary_points(
        source, *spline, *support, *flat, *plane, tolerance, work);
    separation_visits += allowance - work;
    options.max_junction_visits -= allowance - work;
    return point_contact;
  };
  if (sections.discovery.status == SplinePlaneStatus::Unresolved && boundary_point_contact()) {
    return separated_result();
  }
  bool separation_attempted = false;
  const auto finite_separation = [&]() -> std::optional<SplinePlaneFaceCuts> {
    if (sections.discovery.status == SplinePlaneStatus::InvalidInput || separation_attempted ||
        !remaining_surface_boxes || *remaining_surface_boxes < 16 ||
        options.max_junction_visits < 64)
    {
      return {};
    }
    separation_attempted = true;
    const size_t box_allowance = std::min(*remaining_surface_boxes / 3, size_t(8192));
    const size_t trim_allowance = std::min(options.max_junction_visits / 4, size_t(262144));
    size_t boxes = box_allowance;
    ClipWork work{0, 0, trim_allowance};
    const bool clear = prove_finite_spline_plane_separation(
        source, *spline, *support, chart, *flat, *plane, options, boxes, work);
    *remaining_surface_boxes -= box_allowance - boxes;
    separation_visits += trim_allowance - work.predicates;
    options.max_junction_visits -= trim_allowance - work.predicates;
    if (!clear) {
      return {};
    }
    return separated_result();
  };
  if (options.prefer_finite_separation &&
      sections.discovery.status == SplinePlaneStatus::Unresolved)
  {
    if (auto clear = finite_separation()) {
      return std::move(*clear);
    }
  }
  const auto with_separation_work = [&](SplinePlaneFaceCuts result) {
    result.junction_visits += separation_visits;
    return result;
  };
  std::optional<SplineSurfacePlaneSections> known_isolines;
  if (sections.discovery.status == SplinePlaneStatus::Unresolved &&
      sections.discovery.visited < options.max_spline_visits &&
      sections.discovery.coefficient_updates < options.max_spline_coefficient_updates)
  {
    const auto roots = intersect_spline_surface_plane(
        *support, chart, *plane,
        {tolerance, options.max_spline_visits - sections.discovery.visited,
         options.max_spline_coefficient_updates - sections.discovery.coefficient_updates});
    if (roots.status == SplinePlaneStatus::Complete &&
        roots.state == SplinePlaneSectionState::Isolines)
    {
      if (auto clear = recover_spline_plane_root_strips(
              source, *spline, *support, chart, *flat, *plane, options, sections, roots,
              max_verification_visits, max_cuts))
      {
        return with_separation_work(std::move(*clear));
      }
      known_isolines = roots;
    }
    else if (roots.status == SplinePlaneStatus::Unresolved) {
      sections.discovery.visited += roots.visited;
      sections.discovery.coefficient_updates += roots.coefficient_updates;
      if (auto fitted = recover_ruled_plane_section(
              source, *spline, *support, chart, *flat, *plane, options, sections,
              max_verification_visits, max_cuts))
      {
        return with_separation_work(std::move(*fitted));
      }
      if (auto translated = collect_translated_ruling_cuts(
              source, *spline, *support, chart, *flat, *plane, options, sections,
              max_verification_visits, max_cuts))
      {
        return with_separation_work(std::move(*translated));
      }
    }
  }
  if (sections.discovery.status == SplinePlaneStatus::Unresolved && remaining_surface_boxes &&
      *remaining_surface_boxes && max_fit_segments &&
      sections.verification_visits < max_verification_visits)
  {
    if (known_isolines) {
      // The original zero set is already known to run along open knot
      // intervals. Try the bounded trim proof before spending the shared
      // chart work searching for closed contours.
      if (auto clipped = collect_open_mapped_section(
              source, *spline, *support, chart, *flat, *plane, sections, options, max_cuts,
              max_fit_segments, max_verification_visits, *remaining_surface_boxes, true,
              &*known_isolines))
      {
        return with_separation_work(std::move(*clipped));
      }
    }
    PlanarQuadricGraphOptions fit_options;
    fit_options.discovery = options;
    fit_options.max_map_segments = max_fit_segments;
    fit_options.max_intervals = max_cuts;
    const size_t available = max_verification_visits - sections.verification_visits;
    size_t fitting_work = available;
    if (auto loop = collect_surface_contours(
            source, {plane_face, spline_face}, fit_options, *remaining_surface_boxes, fitting_work))
    {
      return {std::move(loop->events),
              std::move(loop->cuts),
              sections.discovery.visited,
              sections.discovery.coefficient_updates,
              separation_visits,
              max_verification_visits - fitting_work,
              loop->segments};
    }
    sections.verification_visits += available - fitting_work;
    if (auto open = collect_open_mapped_section(
            source, *spline, *support, chart, *flat, *plane, sections, options, max_cuts,
            max_fit_segments, max_verification_visits, *remaining_surface_boxes))
    {
      return with_separation_work(std::move(*open));
    }
  }
  try {
    return with_separation_work(clip_spline_sections(
                                source, {spline, flat}, {support, plane}, {&chart, nullptr},
                                sections, options, max_cuts, false, {nullptr, nullptr, coplanar_edges},
                                max_verification_visits -
                                    std::min(max_verification_visits, sections.verification_visits),
                                allow_rounded_plane_projection));
  }
  catch (const std::runtime_error &) {
    if (sections.discovery.status == SplinePlaneStatus::Complete &&
        sections.discovery.state == SplinePlaneSectionState::Isolines &&
        !sections.discovery.isolines.empty() && options.max_junction_visits >= 64)
    {
      const size_t allowance = std::min(options.max_junction_visits / 4, size_t(131072));
      size_t work = allowance;
      const bool shared_rims = std::ranges::all_of(
          sections.discovery.isolines, [&](const SplinePlaneIsoline &isoline) {
            return isoline.fixed_axis == 0 && isoline.root.lower == isoline.root.upper &&
                   shared_spline_sweep_rim_covers_plane_contact(source,
                                                               *spline,
                                                               *support,
                                                               *flat,
                                                               *plane,
                                                               isoline.root.parameter,
                                                               tolerance,
                                                               work);
          });
      separation_visits += allowance - work;
      options.max_junction_visits -= allowance - work;
      if (shared_rims) {
        return separated_result();
      }
    }
    if (sections.discovery.status != SplinePlaneStatus::InvalidInput && boundary_point_contact()) {
      return separated_result();
    }
    if (remaining_surface_boxes) {
      if (auto clipped = collect_open_mapped_section(
              source, *spline, *support, chart, *flat, *plane, sections, options, max_cuts,
              max_fit_segments, max_verification_visits, *remaining_surface_boxes, true))
      {
        return with_separation_work(std::move(*clipped));
      }
    }
    // A support section can coincide with the spline border entirely
    // outside the finite plane face. Keep the usual crossing paths first
    // and allow the bounded trim proof to certify this gap if they fail.
    if (auto clear = finite_separation()) {
      return std::move(*clear);
    }
    throw;
  }
}

bool detail::prove_coplanar_spline_rim_contact(const Model &source,
                                               const std::array<Id, 2> &faces,
                                               const std::array<SurfaceDomain, 2> &charts,
                                               const Surface &plane,
                                               const std::array<Id, 2> &rims,
                                               const BoundaryPlaneOptions &options,
                                               size_t &work)
{
  size_t edges_left = options.max_edges;
  ClipWork remaining{0, 0, work};
  const auto prove_side = [&](int side) -> int {
    const Face &owner = *face(source, faces[side]);
    const Surface &support = *surface(source, owner.surface);
    if (support.spline->poles.size() > remaining.predicates / 2) {
      return 0;
    }
    int sign = 0;
    for (const Vec3 pole : support.spline->poles) {
      remaining.visit();
      Curve point;
      point.origin = pole;
      const auto height = exact::line_plane_sign(plane, point, 0);
      if (!height || (*height && sign && *height != sign)) {
        return 0;
      }
      if (*height) {
        sign = *height;
      }
    }
    if (!sign || !remaining.predicates) {
      return 0;
    }
    const auto sections = intersect_spline_surface_plane(
        support, charts[side], plane, {0, remaining.predicates, remaining.predicates});
    if (sections.visited + sections.coefficient_updates > remaining.predicates) {
      remaining.predicates = 0;
      return 0;
    }
    remaining.visit(sections.visited + sections.coefficient_updates);
    if (sections.status != SplinePlaneStatus::Complete ||
        sections.state != SplinePlaneSectionState::Isolines || sections.isolines.size() != 1)
    {
      return 0;
    }
    const auto &section = sections.isolines.front();
    if (section.root.lower != section.root.upper) {
      return 0;
    }
    const auto trim = prepare_trim(
        source, owner, support, &charts[side], edges_left, options.tolerance.distance, remaining);
    for (const TrimBorder &border : trim.borders) {
      remaining.visit();
      if (border.edge.id != rims[side]) {
        continue;
      }
      const int axis = section.fixed_axis;
      if (border.spatial.kind == CurveKind::Line && border.map.kind == CurveKind::Line &&
          border.map.origin[axis] == section.root.parameter && border.map.u[axis] == 0 &&
          exact::line_plane_sign(plane, border.spatial, border.edge.start) == 0 &&
          exact::line_plane_sign(plane, border.spatial, border.edge.end) == 0 &&
          trim_has_only_isoline_border(trim, border, section, remaining))
      {
        // The UV proof confines contact to this rim. Also prove that the
        // exact lifted rim stays on the original finite spatial line.
        const auto &spline = *support.spline;
        const std::array counts{spline.u_count, spline.v_count};
        const auto &knots = axis == 0 ? spline.u_knots : spline.v_knots;
        const int degree = axis == 0 ? spline.u_degree : spline.v_degree;
        const bool at_start = section.root.parameter == knots.front() &&
                              knots.front() == knots[degree];
        const bool at_end = section.root.parameter == knots.back() &&
                            knots.back() == knots[counts[axis]];
        if (!at_start && !at_end) {
          return 0;
        }
        const size_t fixed = at_start ? 0 : counts[axis] - 1;
        const Curve &line = border.spatial;
        int coordinate = 0;
        for (int i = 1; i < 3; ++i) {
          if (std::abs(line.u[i]) > std::abs(line.u[coordinate])) {
            coordinate = i;
          }
        }
        for (size_t i = 0; i < counts[1 - axis]; ++i) {
          remaining.visit();
          const Vec3 p = spline.poles[axis == 0 ? i * counts[0] + fixed :
                                                  fixed * counts[0] + i];
          const auto offset_at = [&](double t) {
            return exact::product_sum_sign(
                {{p[coordinate]}, {-line.origin[coordinate]}, {-line.u[coordinate], t}});
          };
          const auto start = offset_at(border.edge.start), end = offset_at(border.edge.end);
          if (!start || !end || *start * *end > 0) {
            return 0;
          }
          for (int component = 0; component < 3; ++component) {
            const auto collinear = exact::product_sum_sign(
                {{p[component], line.u[coordinate]},
                 {-line.origin[component], line.u[coordinate]},
                 {-p[coordinate], line.u[component]},
                 {line.origin[coordinate], line.u[component]}});
            if (collinear != 0) {
              return 0;
            }
          }
        }
        return sign;
      }
      break;
    }
    return 0;
  };
  bool proved = false;
  try {
    const int first = prove_side(0);
    proved = first != 0 && first == -prove_side(1);
  }
  catch (const std::runtime_error &) {
    // Keep the full surface intersection search when the rim proof is unavailable.
  }
  work = remaining.predicates;
  return proved;
}

namespace {

struct RectangularSplineTrim {
  FaceTrim trim;
  std::array<size_t, 2> sweep_ends;
  SurfaceDomain domain;
};

bool rectangular_spline_chart(const Face &face, const Surface &support, const SurfaceDomain &chart)
{
  const auto &spline = *support.spline;
  return face.holes.empty() && chart.min[0] == spline.u_knots.front() &&
         chart.max[0] == spline.u_knots.back() && chart.min[1] >= 0 && chart.max[1] <= 1;
}

std::optional<SurfaceDomain> rectangular_spline_trim_domain(
    const Face &face,
    const Surface &support,
    const SurfaceDomain &chart,
    const FaceTrim &trim,
    ClipWork &work,
    std::array<size_t, 2> *sweep_ends = nullptr)
{
  if (!rectangular_spline_chart(face, support, chart)) {
    return {};
  }
  SurfaceDomain domain = chart;
  // The support chart can extend past the two trimmed end rims. Recover
  // the occupied axial interval while retaining the full transverse profile.
  domain.min[1] = 1;
  domain.max[1] = 0;
  for (const TrimBorder &border : trim.borders) {
    for (const double parameter : {border.edge.start, border.edge.end}) {
      work.visit();
      const double height = evaluate(border.map, parameter).y;
      domain.min[1] = std::min(domain.min[1], height);
      domain.max[1] = std::max(domain.max[1], height);
    }
  }
  if (!(chart.min[1] <= domain.min[1] && domain.min[1] < domain.max[1] &&
        domain.max[1] <= chart.max[1]))
  {
    return {};
  }
  std::array<std::vector<std::array<double, 2>>, 4> coverage;
  for (size_t i = 0; i < trim.borders.size(); ++i) {
    work.visit();
    const TrimBorder &border = trim.borders[i];
    const Curve &map = border.map;
    if (map.kind != CurveKind::Line &&
        (map.kind != CurveKind::BSpline || !map.spline || map.spline->degree != 1 ||
         map.spline->poles.size() != 2))
    {
      return {};
    }
    const Vec3 a = evaluate(map, border.edge.start);
    const Vec3 b = evaluate(map, border.edge.end);
    if (!exact_point(map, border.edge.start, a, work) ||
        !exact_point(map, border.edge.end, b, work) || a == b)
    {
      return {};
    }
    const int fixed = a.x == b.x ? 0 : 1;
    const int varying = 1 - fixed;
    if (a[fixed] != b[fixed] || a[varying] == b[varying] ||
        (a[fixed] != domain.min[fixed] && a[fixed] != domain.max[fixed]))
    {
      return {};
    }
    const bool upper = a[fixed] == domain.max[fixed];
    const double begin = a[varying], end = b[varying];
    const auto [low, high] = std::minmax(begin, end);
    coverage[2 * fixed + upper].push_back({low, high});
    if (fixed == 1) {
      if (map.kind != CurveKind::Line) {
        return {};
      }
      if (sweep_ends) {
        (*sweep_ends)[upper] = i;
      }
    }
  }
  for (int side = 0; side < 4; ++side) {
    const int varying = 1 - side / 2;
    auto &segments = coverage[side];
    if (sweep_ends && side >= 2 && segments.size() != 1) {
      return {};
    }
    std::sort(segments.begin(), segments.end());
    double last = domain.min[varying];
    for (const auto &[low, high] : segments) {
      work.visit();
      if (low != last) {
        return {};
      }
      last = high;
    }
    if (last != domain.max[varying]) {
      return {};
    }
  }
  return domain;
}

std::optional<RectangularSplineTrim> rectangular_sweep_trim(
    const Model &source,
    const Face &face,
    const Surface &support,
    const SurfaceDomain &chart,
    size_t &edges_left,
    double tolerance,
    ClipWork &work)
{
  if (!rectangular_spline_chart(face, support, chart)) {
    return {};
  }
  auto trim = prepare_trim(source, face, support, &chart, edges_left, tolerance, work);
  std::array<size_t, 2> sweep_ends;
  const auto domain = rectangular_spline_trim_domain(face, support, chart, trim, work, &sweep_ends);
  if (!domain) {
    return {};
  }
  return RectangularSplineTrim{std::move(trim), sweep_ends, *domain};
}

/** Reuse a plane boundary left by a split of an identical spline chart. The
 * receiving rectangle ends at one tip. The finite plane is wholly past the
 * other tip, so the rest of the continued ruling is outside it. */
bool reuse_adjacent_ruling_at_planar_cap(const Model &source,
                                         const Face &spline_face,
                                         const Surface &support,
                                         const SurfaceDomain &chart,
                                         const FaceTrim &roof,
                                         const Face &plane_face,
                                         const Surface &plane,
                                         const FaceTrim &wall,
                                         const SplinePlaneIsoline &root,
                                         int axis,
                                         double tolerance,
                                         ClipWork &work,
                                         detail::SplinePlaneFaceCuts &result)
{
  if (root.fixed_axis != 0 || root.root.tangent || axis == wall.projection->omitted ||
      std::nextafter(root.root.lower, INFINITY) != root.root.upper)
  {
    return false;
  }
  const auto domain = rectangular_spline_trim_domain(spline_face, support, chart, roof, work);
  if (!domain || !(domain->min[0] < root.root.lower && root.root.upper < domain->max[0]) ||
      root.varying_interval[0] > domain->min[1] || root.varying_interval[1] < domain->max[1])
  {
    return false;
  }
  const int transverse = 3 - axis - wall.projection->omitted;
  const double margin = tolerance / 16;
  for (const TrimBorder &rim : wall.borders) {
    work.visit();
    if (!rim.original->parameter_curve || !straight_spline(rim.spatial)) {
      continue;
    }
    const Edge &edge = rim.edge;
    const auto [low, high] = std::minmax(edge.start, edge.end);
    const bool on_low_end = low == domain->min[1] && low < high && high < domain->max[1];
    const bool on_high_end = high == domain->max[1] && domain->min[1] < low && low < high;
    if (!on_low_end && !on_high_end) {
      continue;
    }
    const auto adjacent = find_adjacent_spline_coedge(
        source, edge.id, support, {spline_face.id, plane_face.id}, work);
    if (!adjacent || !certify_saved_spline_rim(source, *face(source, adjacent->face), edge,
                                               rim.spatial, plane, &root, tolerance, work))
    {
      continue;
    }
    const Curve &map = *adjacent->use->parameter_curve;
    const std::array tips{vertex(source, edge.vertices[0])->position,
                          vertex(source, edge.vertices[1])->position};
    const int roof_end = int((edge.start < edge.end) == on_high_end);
    const int cap_end = 1 - roof_end;
    const double limit = tips[cap_end][axis];
    const int wall_side = tips[roof_end][axis] > limit ? 1 : -1;
    if (std::abs(tips[roof_end][axis] - limit) <= tolerance) {
      continue;
    }
    auto strip = spline_root_strip(root, *domain);
    strip.min[1] = low;
    strip.max[1] = high;
    work.visit(support.spline->poles.size());
    const auto retained = bound_surface(*support.spline, strip);
    if (!retained) {
      continue;
    }
    const auto border_is_clear = [&](const TrimBorder &border) {
      work.visit();
      if (border.edge.id == edge.id) {
        return true;
      }
      if (!axial_wall_border_within(border, axis, limit, wall_side, work)) {
        return false;
      }
      const std::array incident{
          std::ranges::find(border.edge.vertices, edge.vertices[0]) != border.edge.vertices.end(),
          std::ranges::find(border.edge.vertices, edge.vertices[1]) != border.edge.vertices.end()};
      const auto clears = [&](const auto &self, double first, double last, int depth) -> bool {
        const auto bounds = bound_trim_curve(border.spatial, first, last, work);
        if (!bounds) {
          return false;
        }
        for (const int coordinate : {axis, transverse}) {
          if (bounds->max[coordinate] < retained->min[coordinate] ||
              retained->max[coordinate] < bounds->min[coordinate])
          {
            return true;
          }
        }
        for (int end = 0; end < 2; ++end) {
          if (incident[end] && bounds_near_vertex(*bounds, tips[end], margin)) {
            return true;
          }
        }
        const double middle = std::midpoint(first, last);
        return depth > 0 && (incident[0] || incident[1]) && first < middle && middle < last &&
               self(self, first, middle, depth - 1) && self(self, middle, last, depth - 1);
      };
      const auto [first, last] = std::minmax(border.edge.start, border.edge.end);
      return clears(clears, first, last, 64);
    };
    if (!std::ranges::all_of(wall.borders, border_is_clear)) {
      continue;
    }
    std::array<IntersectionEvent, 2> anchors;
    for (int end = 0; end < 2; ++end) {
      const Id id = edge.vertices[end];
      const double parameter = end_parameter(edge, end);
      const Vec3 uv = evaluate(map, parameter);
      anchors[end] = {Id(end + 1), tips[end], {{edge.id, parameter}}, id};
      for (const TrimBorder &border : roof.borders) {
        work.visit();
        for (int other_end = 0; other_end < 2; ++other_end) {
          const double t = end_parameter(border.edge, other_end);
          if (border.edge.vertices[other_end] == id && exact_point(border.map, t, uv, work)) {
            anchors[end].attachments.push_back({border.edge.id, t});
          }
        }
      }
    }
    if (anchors[roof_end].attachments.size() != 3 || anchors[cap_end].attachments.size() != 1) {
      continue;
    }
    result.events.assign(std::make_move_iterator(anchors.begin()),
                         std::make_move_iterator(anchors.end()));
    result.cuts.push_back({1, rim.spatial, edge.start, edge.end, 1, 2,
                           {{plane_face.id, rim.original->reversed, rim.original->parameter_curve,
                             tolerance, true},
                            {adjacent->face, adjacent->use->reversed, adjacent->use->parameter_curve,
                             tolerance, true},
                            {spline_face.id, false, adjacent->use->parameter_curve, tolerance}},
                           edge.id});
    return true;
  }
  return false;
}

/** Prove that a closed profile consists of two strictly monotone arcs on
 * opposite sides of an axis-aligned chord. Their sweeps can only overlap
 * within one corresponding arc or along the two original endpoint rails. */
bool closed_sweep_profile(const Surface &support,
                          const detail::AxisAlignedSplineSweep &sweep,
                          const std::array<double, 3> &u,
                          ClipWork &work)
{
  const auto &spline = *support.spline;
  const auto start = evaluate_spline(spline, u[0], 0);
  const auto middle = evaluate_spline(spline, u[1], 0);
  if (!start || !middle) {
    return false;
  }
  const Vec3 a = start->position, b = middle->position;
  int along = (sweep.world_axis + 1) % 3, across = (sweep.world_axis + 2) % 3;
  if (a[along] == b[along]) {
    std::swap(along, across);
  }
  if (a[along] == b[along] || a[across] != b[across]) {
    return false;
  }
  const auto visit = [&] { work.visit(); };
  const auto coordinate_side = [&](const auto &point, int axis, double value) {
    return coordinate_difference(point[axis], point[3], {value}, {1}, work).back();
  };
  for (int i = 0; i < 3; ++i) {
    const auto point = detail::exact_spline_chart_point(spline, {u[i], 0, 0}, visit);
    if (!point || coordinate_side(*point, along, i == 1 ? b[along] : a[along]) != 0 ||
        coordinate_side(*point, across, a[across]) != 0)
    {
      return false;
    }
  }
  int first_side = 0;
  for (int half = 0; half < 2; ++half) {
    const int direction = (a[along] < b[along]) != bool(half) ? 1 : -1;
    double low = u[half];
    while (low < u[half + 1]) {
      work.visit();
      const double high = std::min(u[half + 1], *std::ranges::upper_bound(spline.u_knots, low));
      const auto controls = detail::exact_isoline_span_controls(spline, 0, 0, low, high, visit);
      if (!controls) {
        return false;
      }
      bool advances = false, enters_half = false;
      for (size_t i = 0; i < controls->size(); ++i) {
        const auto &point = (*controls)[i];
        const auto offset = coordinate_side(point, across, a[across]);
        if (offset == 0) {
          if ((i == 0 && low != u[half]) || (i + 1 == controls->size() && high != u[half + 1])) {
            return false;
          }
        }
        else {
          const int sign = offset > 0 ? 1 : -1;
          if (!first_side && !half) {
            first_side = sign;
          }
          if (sign != (half ? -first_side : first_side)) {
            return false;
          }
          enters_half = true;
        }
        if (i) {
          const auto &previous = (*controls)[i - 1];
          const auto delta = direction * coordinate_difference(
              point[along], point[3], previous[along], previous[3], work).back();
          if (delta < 0) {
            return false;
          }
          advances |= delta > 0;
        }
      }
      if (!advances || !enters_half) {
        return false;
      }
      low = high;
    }
  }
  return true;
}

std::optional<detail::SplinePlaneFaceCuts> collect_closed_spline_sweep_contacts(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    const detail::SplinePlanePairCache *plane_cache,
    ClipWork &work)
{
  if (!plane_cache || plane_cache->pairs.empty() ||
      faces[0]->outer.size() != 4 || faces[1]->outer.size() != 4 ||
      supports[0]->spline->u_count <= size_t(supports[0]->spline->u_degree + 1))
  {
    return {};
  }
  const std::array sweeps{detail::uniform_axis_aligned_spline_sweep(*supports[0]),
                          detail::uniform_axis_aligned_spline_sweep(*supports[1])};
  if (!sweeps[0] || !sweeps[1] ||
      !detail::have_same_spline_sweep_profile(*supports[0], *sweeps[0], *supports[1], *sweeps[1]))
  {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  size_t edges_left = options.max_edges;
  const std::array trims{
      prepare_trim(source, *faces[0], *supports[0], &charts[0], edges_left, tolerance, work),
      prepare_trim(source, *faces[1], *supports[1], &charts[1], edges_left, tolerance, work)};
  const std::array rectangles{detail::affine_trim_rectangle(source, *faces[0], work.predicates),
                              detail::affine_trim_rectangle(source, *faces[1], work.predicates)};
  if (!rectangles[0] || !rectangles[1]) {
    return {};
  }
  const auto native = spline_domain(*supports[0]->spline);
  if (!native) {
    return {};
  }
  const auto &a = rectangles[0]->domain, &b = rectangles[1]->domain;
  const double begin = (*native)[0].min, end = (*native)[0].max;
  const double split = a.min[0] == begin ? a.max[0] : a.min[0];
  if (!(begin < split && split < end)) {
    return {};
  }
  const auto arc_half = [&](const SurfaceDomain &area) -> std::optional<int> {
    if (area.min[1] != 0 || area.max[1] != 1) {
      return {};
    }
    if (area.min[0] == begin && area.max[0] == split) {
      return 0;
    }
    return area.min[0] == split && area.max[0] == end ? std::optional(1) : std::nullopt;
  };
  const auto first = arc_half(a), second = arc_half(b);
  if (!first || !second || !closed_sweep_profile(*supports[0], *sweeps[0], {begin, split, end}, work)) {
    return {};
  }
  detail::SplinePlaneFaceCuts result;
  if (first == second) {
    for (int side = 0; side < 2; ++side) {
      const int other = 1 - side;
      const auto &stations = sweeps[other]->interval;
      const auto [low, high] = std::minmax(stations[0], stations[1]);
      for (int station = 0; station < 2; ++station) {
        const double height = sweeps[side]->interval[station];
        const Id rim = trims[side].borders[rectangles[side]->sides[1][station].front()].edge.id;
        if (height < low || height > high) {
          continue;
        }
        if (height == low || height == high) {
          if (trims[other].borders[rectangles[other]->sides[1][height == stations[1]].front()].edge.id != rim) {
            return {};
          }
          continue;
        }
        const Id receiving_face = faces[other]->id;
        auto pair = plane_cache->pairs.lower_bound({receiving_face, 0});
        bool found = false;
        for (; pair != plane_cache->pairs.end() && pair->first[0] == receiving_face && !found; ++pair) {
          work.visit();
          for (const IntersectionCurve &cut : pair->second.cuts) {
            work.visit();
            if (cut.source_edge == rim) {
              const Edge &original = *edge(source, rim);
              found = std::minmax(cut.start, cut.end) == std::minmax(original.start, original.end);
              if (found) {
                break;
              }
            }
          }
        }
        if (!found) {
          return {};
        }
      }
    }
    return result;
  }
  // The two half charts share only their endpoint rails. Reconcile each
  // end of the finite overlap on the original straight edges.
  for (int side = 0; side < 2; ++side) {
    for (int rail = 0; rail < 2; ++rail) {
      const TrimBorder &from = trims[side].borders[rectangles[side]->sides[0][rail].front()];
      const TrimBorder &to = trims[1 - side].borders[rectangles[1 - side]->sides[0][1 - rail].front()];
      if (from.spatial.kind != CurveKind::Line || to.spatial.kind != CurveKind::Line) {
        return {};
      }
      for (int tip = 0; tip < 2; ++tip) {
        work.visit();
        const Id original = from.edge.vertices[tip];
        const Vec3 p = vertex(source, original)->position;
        const int axis = sweeps[side]->world_axis;
        const auto &stations = sweeps[1 - side]->interval;
        const auto [low, high] = std::minmax(stations[0], stations[1]);
        if (p[axis] < low || p[axis] > high || from.edge.id == to.edge.id) {
          continue;
        }
        const auto hit = detail::exact_line_point_parameter(to.spatial, to.edge, p, tolerance);
        if (!hit || result.events.size() == options.max_events) {
          return {};
        }
        result.events.push_back({Id(result.events.size() + 1), p,
                                 {{from.edge.id, end_parameter(from.edge, tip)},
                                  {to.edge.id, hit->parameter, hit->rounded}}, original});
      }
    }
  }
  return result;
}

std::optional<detail::SplinePlaneFaceCuts> collect_coincident_spline_sweep_rims(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    size_t max_verification_visits,
    size_t max_cuts,
    ClipWork &work)
{
  const std::array sweeps{detail::axis_aligned_spline_sweep(*supports[0]),
                          detail::axis_aligned_spline_sweep(*supports[1])};
  if (!sweeps[0] || !sweeps[1] ||
      !detail::have_same_spline_sweep_profile(*supports[0], *sweeps[0], *supports[1], *sweeps[1]))
  {
    return {};
  }
  const auto first = std::minmax(sweeps[0]->interval[0], sweeps[0]->interval[1]);
  const auto second = std::minmax(sweeps[1]->interval[0], sweeps[1]->interval[1]);
  if (std::max(first.first, second.first) >= std::min(first.second, second.second)) {
    return {};
  }
  size_t edges_left = options.max_edges;
  const double tolerance = options.tolerance.distance;
  const std::array trims{
      rectangular_sweep_trim(source, *faces[0], *supports[0], charts[0], edges_left, tolerance, work),
      rectangular_sweep_trim(source, *faces[1], *supports[1], charts[1], edges_left, tolerance, work)};
  if (!trims[0] || !trims[1]) {
    return {};
  }
  const int axis = sweeps[0]->world_axis;
  std::array<std::array<double, 2>, 2> trim_intervals;
  for (int side = 0; side < 2; ++side) {
    const auto &sweep = sweeps[side]->interval;
    const auto span = detail::exact::product_sum({{sweep[1]}, {-sweep[0]}});
    if (!span) {
      return {};
    }
    for (int end = 0; end < 2; ++end) {
      const TrimBorder &rim = trims[side]->trim.borders[trims[side]->sweep_ends[end]];
      const double world = vertex(source, rim.edge.vertices[0])->position[axis];
      const auto offset = detail::exact::product_sum({{world}, {-sweep[0]}});
      const auto parameter = offset ? detail::exact::rounded_ratio(*offset, *span) : std::nullopt;
      if (!parameter || *parameter != rim.map.origin.y ||
          vertex(source, rim.edge.vertices[1])->position[axis] != world)
      {
        return {};
      }
      trim_intervals[side][end] = world;
    }
    if (trim_intervals[side][0] == trim_intervals[side][1]) {
      return {};
    }
  }
  detail::SplinePlaneFaceCuts result;
  for (int side = 0; side < 2; ++side) {
    const int other = 1 - side;
    const auto &target = sweeps[other]->interval;
    const auto &extent = trim_intervals[other];
    const auto [low, high] = std::minmax(extent[0], extent[1]);
    const auto span = detail::exact::product_sum({{target[1]}, {-target[0]}});
    if (!span) {
      return {};
    }
    for (const size_t index : trims[side]->sweep_ends) {
      const TrimBorder &rim = trims[side]->trim.borders[index];
      const Edge &edge = rim.edge;
      const Vec3 first_point = vertex(source, edge.vertices[0])->position;
      const Vec3 last_point = vertex(source, edge.vertices[1])->position;
      const double world = first_point[axis];
      if (world == low || world == high) {
        const TrimBorder &matching =
            trims[other]->trim.borders[trims[other]->sweep_ends[world == extent[1]]];
        if (matching.edge.id != edge.id) {
          return {};
        }
        continue;
      }
      if (world < low || world > high) {
        continue;
      }
      if (result.cuts.size() == max_cuts || result.events.size() + 2 > options.max_events) {
        return {};
      }
      const auto offset = detail::exact::product_sum({{world}, {-target[0]}});
      const auto parameter = offset ? detail::exact::rounded_ratio(*offset, *span) : std::nullopt;
      if (!parameter || *parameter <= 0 || *parameter >= 1) {
        return {};
      }
      for (int end = 0; end < 2; ++end) {
        const Vec3 expected = evaluate(rim.map, end_parameter(edge, end));
        bool found = false;
        for (const TrimBorder &border : trims[other]->trim.borders) {
          work.visit();
          for (int opposite_end = 0; opposite_end < 2; ++opposite_end) {
            if (border.edge.vertices[opposite_end] == edge.vertices[end]) {
              const Vec3 uv = evaluate(border.map, end_parameter(border.edge, opposite_end));
              if (uv.x != expected.x || uv.y != *parameter) {
                return {};
              }
              found = true;
            }
          }
        }
        if (!found) {
          return {};
        }
      }
      Curve target_map = rim.map;
      target_map.origin.y = *parameter;
      const auto verified = check_parameter_curve(
          rim.spatial, target_map, *supports[other], edge, tolerance, nullptr, nullptr,
          max_verification_visits - result.verification_visits);
      result.verification_visits += verified.visited;
      if (verified.status != ParameterCurveStatus::Verified ||
          result.verification_visits > max_verification_visits)
      {
        return {};
      }
      IntersectionCurve cut;
      cut.curve = rim.spatial;
      cut.start = edge.start;
      cut.end = edge.end;
      cut.source_edge = edge.id;
      for (int end = 0; end < 2; ++end) {
        const Id id = Id(result.events.size() + 1);
        result.events.push_back(
            {id, end == 0 ? first_point : last_point, {{edge.id, end_parameter(edge, end)}},
             edge.vertices[end]});
        (end == 0 ? cut.first_event : cut.last_event) = id;
      }
      bool valid = true;
      for (const Face &owner : source.faces) {
        const auto collect = [&](const std::vector<Coedge> &loop) {
          for (const Coedge &use : loop) {
            work.visit();
            if (use.edge != edge.id) {
              continue;
            }
            auto map = use.parameter_curve;
            if (!map) {
              const Surface &owner_support = *surface(source, owner.surface);
              const auto planar = planar_parameter_curve(rim.spatial, edge, owner_support, tolerance);
              if (!planar) {
                valid = false;
                return;
              }
              map = std::make_shared<const Curve>(*planar);
            }
            cut.uses.push_back({owner.id, use.reversed, std::move(map), tolerance, true});
          }
        };
        collect(owner.outer);
        for (const auto &hole : owner.holes) {
          collect(hole);
        }
      }
      if (!valid || cut.uses.size() != 2) {
        return {};
      }
      cut.uses.push_back(
          {faces[other]->id, false, std::make_shared<const Curve>(std::move(target_map)), tolerance});
      result.cuts.push_back(std::move(cut));
    }
  }
  return result;
}

/** Two perpendicular ruled patches can meet only on a common isocurve
 * when their transverse profiles share one monotone world ordinate. */
bool shared_perpendicular_spline_rims(const Model &source,
                                     const std::array<const Face *, 2> &faces,
                                     const std::array<const Surface *, 2> &supports,
                                     const std::array<SurfaceDomain, 2> &charts,
                                     const BoundaryPlaneOptions &options,
                                     ClipWork &work)
{
  const auto first_axis = detail::axis_aligned_spline_ruling(*supports[0]);
  const auto second_axis = detail::axis_aligned_spline_ruling(*supports[1]);
  if (!first_axis || !second_axis || *first_axis == *second_axis) {
    return false;
  }
  const int common_axis = 3 - *first_axis - *second_axis;
  const auto &a = *supports[0]->spline, &b = *supports[1]->spline;
  if (a.u_degree != b.u_degree || a.u_count != b.u_count || a.u_knots != b.u_knots ||
      a.weights != b.weights)
  {
    return false;
  }
  const double lower = a.poles.front()[common_axis], upper = a.poles[a.u_count - 1][common_axis];
  if (lower == upper) {
    return false;
  }
  for (size_t i = 0; i < a.u_count; ++i) {
    work.visit();
    const double p = a.poles[i][common_axis];
    if (p != b.poles[i][common_axis] ||
        (i && (lower < upper ? p < a.poles[i - 1][common_axis] :
                              p > a.poles[i - 1][common_axis])))
    {
      return false;
    }
  }
  std::optional<std::array<double, 2>> common;
  for (int i : {0, 1}) {
    for (int j : {0, 1}) {
      work.visit(a.u_count);
      if (std::equal(a.poles.begin() + i * a.u_count, a.poles.begin() + (i + 1) * a.u_count,
                     b.poles.begin() + j * b.u_count))
      {
        common = std::array{double(i), double(j)};
      }
    }
  }
  if (!common) {
    return false;
  }
  size_t edges_left = options.max_edges;
  std::array trims{
      prepare_trim(source, *faces[0], *supports[0], &charts[0], edges_left,
                   options.tolerance.distance, work),
      prepare_trim(source, *faces[1], *supports[1], &charts[1], edges_left,
                   options.tolerance.distance, work)};
  struct Rim {
    const TrimBorder *border;
    double low, high;
    Id low_vertex, high_vertex;
  };
  std::array<std::vector<Rim>, 2> intervals;
  for (int side : {0, 1}) {
    std::vector<const TrimBorder *> borders;
    const double v = (*common)[side];
    for (const TrimBorder &border : trims[side].borders) {
      work.visit();
      if (border.map.kind != CurveKind::Line || border.map.origin.y != v || border.map.u.y != 0) {
        continue;
      }
      const Vec3 p = evaluate(border.map, border.edge.start), q = evaluate(border.map, border.edge.end);
      if (p.x == q.x || !exact_point(border.map, border.edge.start, p, work) ||
          !exact_point(border.map, border.edge.end, q, work))
      {
        return false;
      }
      const bool reverse = p.x > q.x;
      intervals[side].push_back({&border, reverse ? q.x : p.x, reverse ? p.x : q.x,
                                 border.edge.vertices[reverse], border.edge.vertices[!reverse]});
      borders.push_back(&border);
    }
    SplinePlaneIsoline isoline{1, {v, v, v, false}};
    if (!trim_has_only_isoline_borders(trims[side], borders, isoline, work, true)) {
      return false;
    }
  }
  for (const auto &a : intervals[0]) {
    for (const auto &b : intervals[1]) {
      work.visit();
      const double low = std::max(a.low, b.low), high = std::min(a.high, b.high);
      if (low > high) {
        continue;
      }
      if (low == high) {
        const Id first = low == a.low ? a.low_vertex : low == a.high ? a.high_vertex : 0;
        const Id second = low == b.low ? b.low_vertex : low == b.high ? b.high_vertex : 0;
        if (!first || first != second) {
          return false;
        }
      }
      else if (a.border->edge.id != b.border->edge.id || a.low != b.low || a.high != b.high ||
               a.low_vertex != b.low_vertex || a.high_vertex != b.high_vertex)
      {
        return false;
      }
    }
  }
  return true;
}

using RulingProfiles = std::array<std::array<Curve, 2>, 2>;
using RulingParameters = std::array<std::array<double, 2>, 2>;

std::optional<std::array<double, 2>> ruling_height_parameter(const Curve &profile,
                                                            int axis,
                                                            double height,
                                                            ClipWork &work)
{
  const auto &curve = *profile.spline;
  const double first = curve.poles.front()[axis], last = curve.poles.back()[axis];
  double low = curve.knots.front(), high = curve.knots.back();
  if (height == first) {
    return std::array{low, low};
  }
  if (height == last) {
    return std::array{high, high};
  }
  if (!(std::min(first, last) < height && height < std::max(first, last))) {
    return {};
  }
  for (int i = 0; i < 64 && std::nextafter(low, high) < high; ++i) {
    const double middle = std::midpoint(low, high);
    const auto sign = chart_coordinate_side(profile, middle, axis, height, work);
    if (!sign) {
      return {};
    }
    if (*sign == 0) {
      return std::array{middle, middle};
    }
    if ((*sign < 0) == (first < last)) {
      low = middle;
    }
    else {
      high = middle;
    }
  }
  return std::array{low, high};
}

struct PerpendicularRulingEnd {
  RulingParameters u;
  SurfaceBounds point;
};

/** At each common height a monotone profile fixes one U on each support.
 * Perpendicular rulings then intersect only when both fixed coordinates fit
 * between the other surface's two boundary profiles. Prove one closed
 * overlap interval bounded by a support limit and a transverse crossing. */
std::optional<std::array<PerpendicularRulingEnd, 2>> perpendicular_ruling_contact_ends(
    const RulingProfiles &profiles, const std::array<int, 2> &axis, ClipWork &work)
{
  const int height_axis = 3 - axis[0] - axis[1];
  std::array<double, 2> heights{-INFINITY, INFINITY};
  std::array<bool, 2> row_increases;
  for (int side = 0; side < 2; ++side) {
    const auto &row = profiles[side][0].spline->poles;
    const auto height = [=](Vec3 p) { return p[height_axis]; };
    work.visit(row.size());
    const double first = height(row.front()), last = height(row.back());
    if (first == last ||
        !(first < last ? std::ranges::is_sorted(row, std::less{}, height) :
                         std::ranges::is_sorted(row, std::greater{}, height)))
    {
      return {};
    }
    heights[0] = std::max(heights[0], std::min(first, last));
    heights[1] = std::min(heights[1], std::max(first, last));
    row_increases[side] = row.front()[axis[side]] < profiles[side][1].spline->poles.front()[axis[side]];
  }
  if (!(heights[0] < heights[1])) {
    return {};
  }
  const auto project = [&](const Curve &profile, int coordinate) {
    RationalBSplineCurve projected = *profile.spline;
    work.visit(projected.poles.size());
    for (Vec3 &pole : projected.poles) {
      pole = {pole[coordinate], pole[height_axis], 0};
    }
    return *bspline_curve(std::move(projected));
  };
  int crossing_side = -1, crossing_row = -1;
  PerpendicularRulingEnd crossing;
  for (int side = 0; side < 2; ++side) {
    const int other = 1 - side;
    const Curve fixed = project(profiles[side][0], axis[other]);
    const auto &knots = fixed.spline->knots;
    for (int row = 0; row < 2; ++row) {
      const Curve limit = project(profiles[other][row], axis[other]);
      const auto &limit_knots = limit.spline->knots;
      const Surface lifted = detail::lift_projected_spline_rim(limit);
      const SurfaceDomain chart{{limit_knots.front(), 0}, {limit_knots.back(), 1}};
      const auto hits = bound_curve_surface_roots(
          fixed, {knots.front(), knots.back()}, {lifted, chart}, work.predicates);
      if (!hits || hits->size() > 1 || (crossing_side != -1 && !hits->empty())) {
        return {};
      }
      if (hits->empty()) {
        continue;
      }
      auto root = hits->front();
      for (int i = 0; i < 8; ++i) {
        work.visit();
        const auto refined = bound_curve_surface_root(fixed, root.parameter, {lifted, root.chart});
        if (!refined) {
          break;
        }
        root = *refined;
      }
      crossing_side = side;
      crossing_row = row;
      crossing.u[side] = root.parameter;
      crossing.u[other] = {root.chart.min[0], root.chart.max[0]};
      const auto point = bound_trim_curve(profiles[other][row], root.chart.min[0], root.chart.max[0], work);
      if (!point || !(heights[0] < point->min[height_axis] && point->max[height_axis] < heights[1])) {
        return {};
      }
      crossing.point = *point;
    }
  }
  if (crossing_side == -1) {
    return {};
  }

  std::optional<PerpendicularRulingEnd> retained;
  bool excluded = false;
  for (const double height : heights) {
    PerpendicularRulingEnd limit;
    std::array<std::array<SurfaceBounds, 2>, 2> bounds;
    for (int side = 0; side < 2; ++side) {
      const auto u = ruling_height_parameter(profiles[side][0], height_axis, height, work);
      if (!u) {
        return {};
      }
      limit.u[side] = *u;
      for (int row = 0; row < 2; ++row) {
        const auto box = bound_trim_curve(profiles[side][row], (*u)[0], (*u)[1], work);
        if (!box) {
          return {};
        }
        bounds[side][row] = *box;
      }
      const int coordinate = axis[1 - side];
      limit.point.min[coordinate] = bounds[side][0].min[coordinate];
      limit.point.max[coordinate] = bounds[side][0].max[coordinate];
    }
    limit.point.min[height_axis] = limit.point.max[height_axis] = height;
    bool inside = true, crosses_limit = false;
    for (int side = 0; side < 2; ++side) {
      const int other = 1 - side, coordinate = axis[other];
      const auto &fixed = bounds[side][0];
      for (int row = 0; row < 2; ++row) {
        const auto &boundary = bounds[other][row];
        const bool lower = row == (row_increases[other] ? 0 : 1);
        inside &= lower ? boundary.max[coordinate] < fixed.min[coordinate] :
                          fixed.max[coordinate] < boundary.min[coordinate];
        if (side == crossing_side && row == crossing_row) {
          crosses_limit = lower ? fixed.max[coordinate] < boundary.min[coordinate] :
                                  boundary.max[coordinate] < fixed.min[coordinate];
        }
      }
    }
    if (inside) {
      retained = limit;
    }
    excluded |= crosses_limit;
  }
  if (!retained || !excluded) {
    return {};
  }
  return std::array{*retained, crossing};
}

bool saved_ruling_map_covers_contact(const Curve &map,
                                      const Edge &rim,
                                      std::array<std::array<double, 2>, 2> parameters,
                                      ClipWork &work)
{
  const double first = evaluate(map, rim.start).x, last = evaluate(map, rim.end).x;
  if (first == last) {
    return false;
  }
  const bool increasing = (first < last) == (rim.start < rim.end);
  if (map.kind == CurveKind::BSpline && map.spline) {
    const auto &poles = map.spline->poles;
    work.visit(poles.size());
    const auto coordinate = [](Vec3 p) { return p.x; };
    if (!(increasing ? std::ranges::is_sorted(poles, std::less{}, coordinate) :
                       std::ranges::is_sorted(poles, std::greater{}, coordinate)))
    {
      return false;
    }
  }
  else if (map.kind != CurveKind::Line) {
    return false;
  }
  for (int end = 0; end < 2; ++end) {
    const double value = end == 0 ? first : last;
    const auto &[low, high] = parameters[end];
    const double roundoff = 1024 * std::numeric_limits<double>::epsilon() *
                            std::max({1., std::abs(low), std::abs(high)});
    const double distance = std::min(uv_tolerance / 16, roundoff);
    if (std::max((long double)value - low, (long double)high - value) > distance) {
      return false;
    }
  }
  return true;
}

std::optional<detail::SplinePlaneFaceCuts> publish_saved_ruling_rim(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const FaceTrim &target,
    int owner,
    const TrimBorder &rim,
    const SavedSplineCoedge &previous,
    double tolerance,
    ClipWork &work)
{
  const int receiver = 1 - owner;
  std::array<const Curve *, 2> maps;
  maps[owner] = rim.original->parameter_curve.get();
  maps[receiver] = previous.use->parameter_curve.get();
  for (int side = 0; side < 2; ++side) {
    const Curve &map = *maps[side];
    if (!detail::spline_trim_in_chart(map, rim.edge, charts[side])) {
      return {};
    }
    const auto fit = check_parameter_curve(rim.spatial, map, *supports[side], rim.edge,
                                           tolerance / 4, nullptr, nullptr,
                                           std::min(size_t(8192), work.predicates));
    work.visit(fit.visited);
    if (fit.status != ParameterCurveStatus::Verified) {
      return {};
    }
  }
  const Curve &map = *maps[receiver];
  const Vec3 uv = evaluate(map, std::midpoint(rim.edge.start, rim.edge.end));
  const auto where = target.classifier.classify({uv.x, uv.y}, uv_tolerance, work.predicates);
  work.visit(where.visited);
  if (where.status != UVArrangementStatus::Success || !where.inside ||
      !std::ranges::all_of(target.borders, [&](const TrimBorder &border) {
        work.visit();
        return border.edge.id != rim.edge.id &&
               (detail::fitted_uv_interiors_separate(
                    map, rim.edge, border.map, border.edge, work.predicates, true) ||
                spline_arcs_clear_at_shared_vertex(
                    rim.edge, map, border.edge, border.map, 4 * uv_tolerance, work,
                    [&](Id, double parameter) { return evaluate(map, parameter); }));
      }))
  {
    return {};
  }
  detail::SplinePlaneFaceCuts result;
  for (int end = 0; end < 2; ++end) {
    const Id id = rim.edge.vertices[end];
    IntersectionEvent event{Id(end + 1), vertex(source, id)->position,
                            {{rim.edge.id, end_parameter(rim.edge, end)}}, id};
    for (const TrimBorder &border : target.borders) {
      work.visit();
      for (int other_end = 0; other_end < 2; ++other_end) {
        if (border.edge.vertices[other_end] == id) {
          event.attachments.push_back({border.edge.id, end_parameter(border.edge, other_end)});
        }
      }
    }
    result.events.push_back(std::move(event));
  }
  result.cuts.push_back(
      {1, rim.spatial, rim.edge.start, rim.edge.end, 1, 2,
       {{faces[owner]->id, rim.original->reversed, rim.original->parameter_curve, tolerance, true},
        {previous.face, previous.use->reversed, previous.use->parameter_curve, tolerance, true},
        {faces[receiver]->id, false, previous.use->parameter_curve, tolerance, false}},
       rim.edge.id});
  return result;
}

Curve ruling_boundary_profile(const RationalBSplineSurface &spline, int row, ClipWork &work)
{
  const size_t first = row * spline.u_count, last = first + spline.u_count;
  work.visit(spline.u_count);
  return *bspline_curve(
      {spline.u_degree, spline.u_knots,
       {spline.poles.begin() + first, spline.poles.begin() + last},
       {spline.weights.begin() + first, spline.weights.begin() + last}});
}

std::optional<detail::SplinePlaneFaceCuts> collect_saved_perpendicular_ruling_rim(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    size_t max_cuts,
    ClipWork &work)
{
  const auto first_axis = detail::axis_aligned_spline_ruling(*supports[0]);
  const auto second_axis = detail::axis_aligned_spline_ruling(*supports[1]);
  if (!first_axis || !second_axis || *first_axis == *second_axis || !max_cuts || options.max_events < 2) {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  size_t edges_left = options.max_edges;
  const std::array trims{
      prepare_trim(source, *faces[0], *supports[0], &charts[0], edges_left, tolerance, work),
      prepare_trim(source, *faces[1], *supports[1], &charts[1], edges_left, tolerance, work)};
  std::optional<std::array<PerpendicularRulingEnd, 2>> endpoints;
  for (int owner = 0; owner < 2; ++owner) {
    const int receiver = 1 - owner;
    for (const TrimBorder &rim : trims[owner].borders) {
      work.visit();
      if (!rim.spatial.spline || !rim.original->parameter_curve) {
        continue;
      }
      const auto previous = find_adjacent_spline_coedge(
          source, rim.edge.id, *supports[receiver], {faces[0]->id, faces[1]->id}, work);
      if (!previous) {
        continue;
      }
      if (!endpoints) {
        RulingProfiles profiles;
        for (int side = 0; side < 2; ++side) {
          const auto &patch = *supports[side]->spline;
          for (int row = 0; row < 2; ++row) {
            profiles[side][row] = ruling_boundary_profile(patch, row, work);
          }
        }
        endpoints = perpendicular_ruling_contact_ends(profiles, {*first_axis, *second_axis}, work);
        if (!endpoints) {
          return {};
        }
      }

      std::array tips{(*endpoints)[0], (*endpoints)[1]};
      const auto near = [&](const PerpendicularRulingEnd &tip, int end) {
        const Vec3 position = vertex(source, rim.edge.vertices[end])->position;
        const double roundoff = 1024 * std::numeric_limits<double>::epsilon() *
                                std::max(1., length(position));
        return bounds_near_vertex(tip.point, position, std::min(tolerance / 16, roundoff));
      };
      if (!near(tips[0], 0)) {
        std::swap(tips[0], tips[1]);
      }
      if (!near(tips[0], 0) || !near(tips[1], 1)) {
        continue;
      }
      std::array<const Curve *, 2> maps;
      maps[owner] = rim.original->parameter_curve.get();
      maps[receiver] = previous->use->parameter_curve.get();
      if (!saved_ruling_map_covers_contact(
              *maps[owner], rim.edge, {tips[0].u[owner], tips[1].u[owner]}, work) ||
          !saved_ruling_map_covers_contact(
              *maps[receiver], rim.edge, {tips[0].u[receiver], tips[1].u[receiver]}, work))
      {
        continue;
      }
      if (auto saved = publish_saved_ruling_rim(
              source, faces, supports, charts, trims[receiver], owner, rim, *previous, tolerance, work))
      {
        return saved;
      }
    }
  }
  return {};
}

std::optional<std::array<double, 2>> parallel_ruling_overlap(
    const Surface &owner,
    SurfaceDomain owner_strip,
    const Surface &receiver,
    SurfaceDomain receiver_strip,
    int axis,
    ClipWork &work)
{
  work.visit(receiver.spline->poles.size());
  const auto extent = bound_surface(*receiver.spline, receiver_strip);
  if (!extent) {
    return {};
  }
  std::array<SurfaceBounds, 2> rows;
  for (int row = 0; row < 2; ++row) {
    const auto profile = ruling_boundary_profile(*owner.spline, row, work);
    const auto bounds = bound_trim_curve(profile, owner_strip.min[0], owner_strip.max[0], work);
    if (!bounds) {
      return {};
    }
    rows[row] = *bounds;
  }
  std::array range{owner_strip.min[1], owner_strip.max[1]};
  const auto clip = [&](double first, double last, double limit, bool minimum) {
    if (first == last) {
      return minimum ? first >= limit : first <= limit;
    }
    work.visit(3);
    auto numerator = detail::exact::product_sum({{limit}, {-first}});
    auto denominator = detail::exact::product_sum({{last}, {-first}});
    const auto t = numerator && denominator ? detail::exact::rounded_ratio(*numerator, *denominator) :
                                               std::nullopt;
    if (!t) {
      return false;
    }
    if (minimum == (first < last)) {
      range[0] = std::max(range[0], std::nextafter(*t, -INFINITY));
    }
    else {
      range[1] = std::min(range[1], std::nextafter(*t, INFINITY));
    }
    return range[0] < range[1];
  };
  // At each U in the root enclosure the ruling is affine in V. The two
  // row bounds give upper and lower affine bounds on its axis coordinate.
  if (!clip(rows[0].max[axis], rows[1].max[axis], extent->min[axis], true) ||
      !clip(rows[0].min[axis], rows[1].min[axis], extent->max[axis], false))
  {
    return {};
  }
  return range;
}

/** Any extra part of the line would have to enter the owner trim between a
 * retained endpoint and a limit of the receiving support. Clear every trim
 * border across the whole projected root strip before testing those tails. */
bool saved_parallel_rim_limits_owner(const Model &source,
                                     const Surface &owner,
                                     const FaceTrim &trim,
                                     const TrimBorder &rim,
                                     SurfaceDomain strip,
                                     const std::array<double, 2> &line_range,
                                     int axis,
                                     double tolerance,
                                     ClipWork &work)
{
  const auto &edge = rim.edge;
  const std::array v{evaluate(rim.map, edge.start).y, evaluate(rim.map, edge.end).y};
  if (v[0] == v[1]) {
    return false;
  }
  if (rim.map.kind == CurveKind::BSpline && rim.map.spline) {
    const auto &poles = rim.map.spline->poles;
    const bool increasing = (v[0] < v[1]) == (edge.start < edge.end);
    work.visit(poles.size());
    if (!(increasing ? std::ranges::is_sorted(poles, std::less{}, &Vec3::y) :
                       std::ranges::is_sorted(poles, std::greater{}, &Vec3::y)))
    {
      return false;
    }
  }
  else if (rim.map.kind != CurveKind::Line) {
    return false;
  }
  const std::array positions{vertex(source, edge.vertices[0])->position,
                             vertex(source, edge.vertices[1])->position};
  for (int end = 0; end < 2; ++end) {
    const SurfaceDomain box{
        {strip.min[0], std::max(strip.min[1], std::nextafter(v[end], -INFINITY))},
        {strip.max[0], std::min(strip.max[1], std::nextafter(v[end], INFINITY))}};
    work.visit(owner.spline->poles.size());
    const auto point = bound_surface(*owner.spline, box);
    if (!point || !bounds_near_vertex(*point, positions[end], tolerance / 16)) {
      return false;
    }
  }
  double width = 0;
  for (size_t i = 0; i < owner.spline->u_count; ++i) {
    work.visit();
    const auto &poles = owner.spline->poles;
    const double delta = std::abs(poles[i + owner.spline->u_count][axis] - poles[i][axis]);
    width = std::max(width, std::nextafter(delta, INFINITY));
  }
  const double pad = std::min(uv_tolerance / 8, (tolerance / 32) / width);
  const auto [first, last] = std::minmax(v[0], v[1]);
  if (!(pad > 0) || first < line_range[0] - pad || last > line_range[1] + pad) {
    return false;
  }
  const auto &poles = owner.spline->poles;
  const bool increasing = poles[owner.spline->u_count][axis] > poles.front()[axis];
  std::array<bool, 2> axis_tip;
  for (int end = 0; end < 2; ++end) {
    axis_tip[end] = true;
    for (int direction : {-1, 1}) {
      const double sample = v[end] + direction * pad;
      if (sample < line_range[0] || sample > line_range[1]) {
        continue;
      }
      const SurfaceDomain band{{strip.min[0], std::nextafter(sample, -INFINITY)},
                               {strip.max[0], std::nextafter(sample, INFINITY)}};
      work.visit(poles.size());
      const auto bounds = bound_surface(*owner.spline, band);
      const double position = positions[end][axis];
      const bool on_high_side = (direction == 1) == increasing;
      axis_tip[end] &= bounds && (on_high_side ? position < bounds->min[axis] :
                                                bounds->max[axis] < position);
    }
  }
  for (const TrimBorder &border : trim.borders) {
    work.visit();
    if (border.edge.id == edge.id) {
      continue;
    }
    const auto shares = [&](int end) {
      return std::ranges::find(border.edge.vertices, edge.vertices[end]) != border.edge.vertices.end();
    };
    // A border in a transverse plane can only meet the ruling at one
    // world coordinate. The known endpoint band encloses that crossing.
    const auto in_endpoint_plane = [&](int end) {
      if (!axis_tip[end] || !shares(end)) {
        return false;
      }
      const double position = positions[end][axis];
      const Curve &curve = border.spatial;
      if (curve.kind == CurveKind::Line) {
        return curve.origin[axis] == position && curve.u[axis] == 0;
      }
      return curve.spline && std::ranges::all_of(curve.spline->poles, [&](Vec3 point) {
        work.visit();
        return point[axis] == position;
      });
    };
    if (in_endpoint_plane(0) || in_endpoint_plane(1)) {
      continue;
    }
    const auto clears = [&](const auto &self, double low, double high, int depth) -> bool {
      const auto box = bound_trim_curve(border.map, low, high, work);
      if (!box) {
        return false;
      }
      if (box->max.x < strip.min[0] || strip.max[0] < box->min.x ||
          box->max.y < line_range[0] || line_range[1] < box->min.y)
      {
        return true;
      }
      for (int end = 0; end < 2; ++end) {
        if (shares(end) && box->min.y >= v[end] - pad && box->max.y <= v[end] + pad &&
            curve_interval_near_vertex(border.spatial, low, high, positions[end], tolerance, work))
        {
          return true;
        }
      }
      const double middle = std::midpoint(low, high);
      return depth > 0 && (shares(0) || shares(1)) && low < middle && middle < high &&
             self(self, low, middle, depth - 1) && self(self, middle, high, depth - 1);
    };
    const auto [low, high] = std::minmax(border.edge.start, border.edge.end);
    if (!clears(clears, low, high, 64)) {
      return false;
    }
  }
  for (const auto gap : {std::array{line_range[0], std::min(first - pad, line_range[1])},
                         std::array{std::max(last + pad, line_range[0]), line_range[1]}})
  {
    if (gap[0] < gap[1]) {
      const double middle = std::midpoint(gap[0], gap[1]);
      const auto state = trim.classifier.classify_enclosure(
          {strip.min[0], std::nextafter(middle, -INFINITY)},
          {strip.max[0], std::nextafter(middle, INFINITY)}, work.predicates);
      work.visit(state.visited);
      if (state.status != UVArrangementStatus::Success || state.inside) {
        return false;
      }
    }
  }
  return true;
}

std::optional<detail::SplinePlaneFaceCuts> collect_saved_parallel_ruling_rim(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    size_t max_cuts,
    ClipWork &work)
{
  const auto axis = detail::axis_aligned_spline_ruling(*supports[0]);
  if (!axis || axis != detail::axis_aligned_spline_ruling(*supports[1]) ||
      !max_cuts || options.max_events < 2)
  {
    return {};
  }
  const double tolerance = options.tolerance.distance;
  size_t edges_left = options.max_edges;
  const std::array trims{
      prepare_trim(source, *faces[0], *supports[0], &charts[0], edges_left, tolerance, work),
      prepare_trim(source, *faces[1], *supports[1], &charts[1], edges_left, tolerance, work)};
  const std::array coordinates{(*axis + 1) % 3, (*axis + 2) % 3};
  std::optional<SurfaceBounds> projection;
  auto strips = charts;
  for (int owner = 0; owner < 2; ++owner) {
    const int receiver = 1 - owner;
    for (const TrimBorder &rim : trims[owner].borders) {
      work.visit();
      if (!rim.spatial.spline || !rim.original->parameter_curve) {
        continue;
      }
      const Vec3 first_tip = vertex(source, rim.edge.vertices[0])->position;
      const Vec3 second_tip = vertex(source, rim.edge.vertices[1])->position;
      if (std::ranges::any_of(coordinates, [&](int coordinate) {
            return std::abs(first_tip[coordinate] - second_tip[coordinate]) > tolerance / 16;
          }))
      {
        continue;
      }
      const auto previous = find_adjacent_spline_coedge(
          source, rim.edge.id, *supports[receiver], {faces[0]->id, faces[1]->id}, work);
      if (!previous) {
        continue;
      }
      if (!projection) {
        const auto project = [&](const Surface &support) {
          auto profile = *ruling_boundary_profile(*support.spline, 0, work).spline;
          for (Vec3 &pole : profile.poles) {
            pole = {pole[coordinates[0]], pole[coordinates[1]], 0};
          }
          return *bspline_curve(std::move(profile));
        };
        const Curve first = project(*supports[0]), second = project(*supports[1]);
        const Surface lifted = detail::lift_projected_spline_rim(second);
        const auto interval = std::array{first.spline->knots.front(), first.spline->knots.back()};
        const auto hits = bound_curve_surface_roots(
            first, interval,
            {lifted, {{second.spline->knots.front(), 0}, {second.spline->knots.back(), 1}}},
            work.predicates);
        if (!hits || hits->size() != 1) {
          return {};
        }
        auto root = hits->front();
        for (int i = 0; i < 8; ++i) {
          work.visit();
          const auto refined = bound_curve_surface_root(first, root.parameter, {lifted, root.chart});
          if (!refined) {
            break;
          }
          root = *refined;
        }
        strips[0].min[0] = root.parameter[0];
        strips[0].max[0] = root.parameter[1];
        strips[1].min[0] = root.chart.min[0];
        strips[1].max[0] = root.chart.max[0];
        for (int side = 0; side < 2; ++side) {
          if (charts[side].min[0] > strips[side].min[0] ||
              !(strips[side].min[0] < strips[side].max[0]) ||
              strips[side].max[0] > charts[side].max[0])
          {
            return {};
          }
        }
        projection = bound_trim_curve(first, root.parameter[0], root.parameter[1], work);
        if (!projection) {
          return {};
        }
      }
      const auto near_line = [&](Vec3 min, Vec3 max) {
        for (int i = 0; i < 2; ++i) {
          const int coordinate = coordinates[i];
          if (std::max((long double)max[coordinate] - projection->min[i],
                       (long double)projection->max[i] - min[coordinate]) > tolerance / 32)
          {
            return false;
          }
        }
        return true;
      };
      if (!std::ranges::all_of(rim.spatial.spline->poles, [&](Vec3 point) {
            work.visit();
            return near_line(point, point);
          }))
      {
        const auto bounds = bound_trim_curve(rim.spatial, rim.edge.start, rim.edge.end, work);
        if (!bounds || !near_line(bounds->min, bounds->max)) {
          continue;
        }
      }
      const auto range = parallel_ruling_overlap(
          *supports[owner], strips[owner], *supports[receiver], strips[receiver], *axis, work);
      if (!range || !saved_parallel_rim_limits_owner(
                        source, *supports[owner], trims[owner], rim, strips[owner], *range,
                        *axis, tolerance, work))
      {
        continue;
      }
      if (auto saved = publish_saved_ruling_rim(
              source, faces, supports, charts, trims[receiver], owner, rim, *previous, tolerance, work))
      {
        return saved;
      }
    }
  }
  return {};
}

std::optional<detail::SplinePlaneFaceCuts> collect_crossing_spline_sweeps(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    size_t max_verification_visits,
    size_t max_cuts,
    ClipWork &work)
{
  const std::array sweeps{detail::axis_aligned_spline_sweep(*supports[0]),
                          detail::axis_aligned_spline_sweep(*supports[1])};
  if (!sweeps[0] || !sweeps[1] || sweeps[0]->world_axis == sweeps[1]->world_axis || !max_cuts ||
      options.max_events < 2)
  {
    return {};
  }
  const int first_axis = sweeps[0]->world_axis, second_axis = sweeps[1]->world_axis;
  const int common_axis = 3 - first_axis - second_axis;
  const auto &a = *supports[0]->spline, &b = *supports[1]->spline;
  const size_t count = a.u_count;
  if (count > size_t(detail::max_exact_spline_degree) || count != b.u_count ||
      a.u_knots != b.u_knots || a.u_knots.front() != 0 || a.u_knots.back() != 1)
  {
    return {};
  }
  const double first = a.poles[0][common_axis], last = a.poles[count - 1][common_axis];
  if (first == last) {
    return {};
  }
  const bool reverse = first != b.poles[0][common_axis];
  RationalBSplineCurve section;
  section.degree = a.u_degree;
  section.knots = a.u_knots;
  for (size_t i = 0; i < count; ++i) {
    work.visit();
    const size_t j = reverse ? count - 1 - i : i;
    const double ordinate = a.poles[i][common_axis];
    if (ordinate != b.poles[j][common_axis] || a.weights[i] != b.weights[j]) {
      return {};
    }
    if (i > 0) {
      const double previous = a.poles[i - 1][common_axis];
      if (first < last ? ordinate < previous : previous < ordinate) {
        return {};
      }
    }
    Vec3 pole = a.poles[i];
    pole[first_axis] = b.poles[j][first_axis];
    section.poles.push_back(pole);
    section.weights.push_back(a.weights[i]);
  }
  // Both profiles have the same strictly monotone common ordinate. At
  // each matching parameter the two swept lines are perpendicular and
  // meet at these original coordinates. This accounts for the entire cut.
  const double tolerance = options.tolerance.distance;
  size_t edges_left = options.max_edges;
  std::array<RectangularSplineTrim, 2> trims;
  for (int side = 0; side < 2; ++side) {
    auto trim = rectangular_sweep_trim(
        source, *faces[side], *supports[side], charts[side], edges_left, tolerance, work);
    if (!trim) {
      return {};
    }
    trims[side] = std::move(*trim);
  }
  const auto shared_corner = [&](Vec3 position) {
    std::set<Id> vertices;
    for (const TrimBorder &border : trims[0].trim.borders) {
      for (Id id : border.edge.vertices) {
        work.visit();
        if (vertex(source, id)->position == position) {
          vertices.insert(id);
        }
      }
    }
    for (const TrimBorder &border : trims[1].trim.borders) {
      for (Id id : border.edge.vertices) {
        work.visit();
        if (vertices.contains(id)) {
          return true;
        }
      }
    }
    return false;
  };
  // The complete support section can lie outside a trimmed sweep. Compare
  // its original controls to the finite chart end in exact arithmetic.
  // Positive Bézier weights then place the open section strictly outside.
  for (int side = 0; side < 2; ++side) {
    const auto &sweep = *sweeps[side];
    const auto &domain = trims[side].domain;
    const auto [begin, end] = sweep.interval;
    const int direction = begin < end ? 1 : -1;
    for (int bound = 0; bound < 2; ++bound) {
      const double v = bound ? domain.max[1] : domain.min[1];
      const int outward = bound ? direction : -direction;
      std::array<int, detail::max_exact_spline_degree> signs;
      std::span finite_signs(signs.data(), count);
      for (size_t i = 0; i < count; ++i) {
        const Vec3 pole = section.poles[i];
        work.visit();
        const auto sign = detail::exact::product_sum_sign(
            {{pole[sweep.world_axis]}, {-begin}, {begin, v}, {-end, v}});
        if (!sign) {
          return {};
        }
        signs[i] = outward * *sign;
      }
      if (std::ranges::all_of(finite_signs, [](int sign) { return sign >= 0; }) &&
          std::ranges::any_of(finite_signs, [](int sign) { return sign > 0; }) &&
          (signs.front() > 0 || shared_corner(section.poles.front())) &&
          (finite_signs.back() > 0 || shared_corner(section.poles.back())))
      {
        return detail::SplinePlaneFaceCuts{};
      }
    }
  }
  const auto spatial = bspline_curve(section);
  if (!spatial) {
    return {};
  }
  detail::SplinePlaneFaceCuts result;
  result.events = {{1, section.poles.front(), {}}, {2, section.poles.back(), {}}};
  IntersectionCurve cut{0, *spatial, 0, 1, 1, 2};
  for (int side = 0; side < 2; ++side) {
    const bool reverse_profile = side == 1 && reverse;
    const auto &sweep = *sweeps[side];
    const auto [low, high] = std::minmax(sweep.interval[0], sweep.interval[1]);
    const auto extent = detail::exact::product_sum({{sweep.interval[1]}, {-sweep.interval[0]}});
    if (!extent) {
      return {};
    }
    std::vector<double> axial;
    bool above_start = false, below_end = false;
    for (Vec3 pole : section.poles) {
      work.visit();
      const double coordinate = pole[sweep.world_axis];
      if (coordinate < low || coordinate > high) {
        return {};
      }
      const auto offset = detail::exact::product_sum({{coordinate}, {-sweep.interval[0]}});
      const auto parameter = offset ? detail::exact::rounded_ratio(*offset, *extent) : std::nullopt;
      if (!parameter || (*parameter == 0) != (coordinate == sweep.interval[0]) ||
          (*parameter == 1) != (coordinate == sweep.interval[1]))
      {
        return {};
      }
      above_start |= *parameter > 0;
      below_end |= *parameter < 1;
      axial.push_back(*parameter);
    }
    // A cut can end on a sweep rim. Its open interval must still lie
    // strictly inside both axial bounds, since its positive weights blend
    // all of the control ordinates.
    if (!above_start || !below_end) {
      return {};
    }
    RationalBSplineCurve uv;
    uv.degree = int(count);
    uv.knots.assign(count + 1, 0);
    uv.knots.insert(uv.knots.end(), count + 1, 1);
    // Multiply the affine profile parameter by the original weight,
    // and elevate the other coordinate and weight to the same degree.
    for (size_t i = 0; i <= count; ++i) {
      work.visit();
      const long double left = i ? (long double)i * section.weights[i - 1] : 0;
      const long double right = i < count ? (long double)(count - i) * section.weights[i] : 0;
      const long double weight = left + right;
      const long double lift = (i ? left * axial[i - 1] : 0) +
                               (i < count ? right * axial[i] : 0);
      uv.poles.push_back({double((reverse_profile ? right : left) / weight),
                          double(lift / weight),
                          0});
      uv.weights.push_back(double(weight / count));
    }
    const auto map = bspline_curve(std::move(uv));
    if (!map) {
      return {};
    }
    const Edge interval{0, 0, {}, 0, 1};
    const auto verified = check_parameter_curve(
        *spatial, *map, *supports[side], interval, tolerance, nullptr, nullptr,
        max_verification_visits - result.verification_visits);
    result.verification_visits += verified.visited;
    if (verified.status != ParameterCurveStatus::Verified ||
        result.verification_visits > max_verification_visits)
    {
      return {};
    }
    for (int end = 0; end < 2; ++end) {
      auto &event = result.events[end];
      const Vec3 uv_end{double(reverse_profile ? 1 - end : end),
                        end ? axial.back() : axial.front(), 0};
      const size_t initial_attachments = event.attachments.size();
      std::optional<Id> corner;
      for (const TrimBorder &border : trims[side].trim.borders) {
        work.visit();
        bool attached_endpoint = false;
        for (int i = 0; i < 2; ++i) {
          const Id vertex_id = border.edge.vertices[i];
          const double parameter = end_parameter(border.edge, i);
          if (vertex(source, vertex_id)->position != event.position ||
              evaluate(border.map, parameter) != uv_end)
          {
            continue;
          }
          if ((corner && *corner != vertex_id) ||
              (!corner && event.attachments.size() != initial_attachments))
          {
            return {};
          }
          corner = vertex_id;
          attached_endpoint = true;
          event.attachments.push_back({border.edge.id, parameter});
        }
        if (attached_endpoint) {
          continue;
        }
        const auto hit = detail::exact_line_point_parameter(
            border.spatial, border.edge, event.position, tolerance);
        if (!hit) {
          continue;
        }
        if (event.attachments.size() != initial_attachments ||
            evaluate(border.map, hit->parameter).x != uv_end.x)
        {
          return {};
        }
        event.attachments.push_back({border.edge.id, hit->parameter, hit->rounded});
      }
      if (event.attachments.size() == initial_attachments) {
        return {};
      }
    }
    cut.uses.push_back({faces[side]->id, false, std::make_shared<const Curve>(*map), tolerance});
  }
  result.cuts.push_back(std::move(cut));
  return result;
}

std::optional<detail::SplinePlaneFaceCuts> collect_variable_spline_sweep_rim(
    const Model &source,
    const std::array<const Face *, 2> &faces,
    const std::array<const Surface *, 2> &supports,
    const std::array<SurfaceDomain, 2> &charts,
    const BoundaryPlaneOptions &options,
    size_t max_verification_visits,
    size_t max_cuts,
    ClipWork &work)
{
  const auto &a = *supports[0]->spline, &b = *supports[1]->spline;
  const auto a_axis = detail::axis_aligned_spline_ruling(*supports[0]);
  const auto b_axis = detail::axis_aligned_spline_ruling(*supports[1]);
  if (!a_axis || !b_axis || a.u_knots != b.u_knots || a.u_knots.front() != 0 ||
      a.u_knots.back() != 1 || a.u_count != b.u_count ||
      a.u_count > size_t(detail::max_exact_spline_degree))
  {
    return {};
  }
  const bool parallel = *a_axis == *b_axis;
  const size_t count = a.u_count;
  const auto matching_profile = [&](int direction, bool reverse) -> std::optional<bool> {
    const double first = a.poles[0][direction], last = a.poles[count - 1][direction];
    if (first == last) {
      return {};
    }
    bool equal = true, below = true, above = true;
    for (size_t i = 0; i < count; ++i) {
      work.visit();
      const size_t j = reverse ? count - 1 - i : i;
      const double value = a.poles[i][direction];
      if (value != b.poles[j][direction] || a.weights[i] != b.weights[j] ||
          (i && ((first < last && value < a.poles[i - 1][direction]) ||
                 (first > last && value > a.poles[i - 1][direction]))))
      {
        return {};
      }
      if (parallel) {
        const int transverse = 3 - *a_axis - direction;
        const double x = a.poles[i][transverse], y = b.poles[j][transverse];
        equal &= x == y;
        below &= x < y;
        above &= x > y;
      }
    }
    // Equal positive weights preserve strict ordering at every matching
    // ordinate. One strictly monotone coordinate excludes other matches.
    return equal || below || above ? std::optional(!equal) : std::nullopt;
  };
  std::optional<bool> reversed;
  for (bool reverse : {false, true}) {
    auto relation = matching_profile(parallel ? (*a_axis + 1) % 3 : 3 - *a_axis - *b_axis,
                                     reverse);
    if (!relation && parallel) {
      relation = matching_profile((*a_axis + 2) % 3, reverse);
    }
    if (relation) {
      if (*relation) {
        return detail::SplinePlaneFaceCuts{};
      }
      reversed = reverse;
      break;
    }
  }
  if (!reversed) {
    return {};
  }
  size_t edges_left = options.max_edges;
  const double tolerance = options.tolerance.distance;
  const std::array trims{
      rectangular_sweep_trim(source, *faces[0], *supports[0], charts[0], edges_left, tolerance, work),
      rectangular_sweep_trim(source, *faces[1], *supports[1], charts[1], edges_left, tolerance, work)};
  if (!trims[0] || !trims[1] || trims[0]->domain.min[1] != 0 || trims[0]->domain.max[1] != 1 ||
      trims[1]->domain.min[1] != 0 || trims[1]->domain.max[1] != 1)
  {
    return {};
  }
  const std::array patches{&a, &b};
  const std::array axes{*a_axis, *b_axis};
  detail::SplinePlaneFaceCuts result;
  bool resolved_crossing = false;
  for (int side : {0, 1}) {
    const auto &owner = *patches[side], &other = *patches[1 - side];
    const int sweep_axis = axes[side], target_axis = axes[1 - side];
    for (const size_t rim_index : trims[side]->sweep_ends) {
      const auto &rim = trims[side]->trim.borders[rim_index];
      const bool last_row = rim.map.origin.y == 1;
      if (!rim.spatial.spline || rim.spatial.spline->knots != owner.u_knots ||
          std::minmax(rim.edge.start, rim.edge.end) != std::minmax(0., 1.) ||
          rim.map.u.y != 0 ||
          !((rim.map.origin.x == 0 && rim.map.u.x == 1) ||
            (rim.map.origin.x == 1 && rim.map.u.x == -1)))
      {
        return {};
      }
      const bool reverse_rim = rim.map.u.x < 0;
      const bool reverse_target = reverse_rim != *reversed;
      bool at_start = true, at_end = true, within_ruling = true;
      bool outside_start = true, outside_end = true;
      bool at_or_above_start = true, at_or_below_end = true;
      RationalBSplineCurve uv;
      uv.degree = int(count);
      uv.knots.assign(count + 1, 0);
      uv.knots.insert(uv.knots.end(), count + 1, 1);
      std::vector<long double> numerator, denominator;
      for (size_t i = 0; i < count; ++i) {
        work.visit();
        const size_t j = reverse_rim ? count - 1 - i : i;
        const size_t k = reverse_target ? count - 1 - i : i;
        const Vec3 point = owner.poles[(last_row ? count : 0) + j];
        if (rim.spatial.spline->poles[i] != point ||
            rim.spatial.spline->weights[i] != owner.weights[j])
        {
          return {};
        }
        if (!parallel && point[sweep_axis] != other.poles[k][sweep_axis]) {
          within_ruling = false;
          break;
        }
        const double from = other.poles[k][target_axis], to = other.poles[count + k][target_axis];
        const double x = point[target_axis];
        at_start &= x == from;
        at_end &= x == to;
        outside_start &= from < to ? x < from : x > from;
        outside_end &= from < to ? x > to : x < to;
        at_or_above_start &= from < to ? x >= from : x <= from;
        at_or_below_end &= from < to ? x <= to : x >= to;
        const long double sign = from < to ? 1.0L : -1.0L;
        const long double weight = rim.spatial.spline->weights[i];
        numerator.push_back(sign * ((long double)x - from) * weight);
        denominator.push_back(sign * ((long double)to - from) * weight);
      }
      if (!within_ruling) {
        if (parallel) {
          return {};
        }
        continue;
      }
      if (outside_start || outside_end) {
        resolved_crossing = true;
        continue;
      }
      if (at_start || at_end) {
        const size_t target = trims[1 - side]->sweep_ends[at_end];
        if (trims[1 - side]->trim.borders[target].edge.id != rim.edge.id) {
          return {};
        }
        resolved_crossing = true;
        continue;
      }
      for (size_t i = 0; i <= count; ++i) {
        work.visit();
        const long double left = i ? (long double)i * denominator[i - 1] : 0;
        const long double right = i < count ? (long double)(count - i) * denominator[i] : 0;
        const long double weight = left + right;
        const long double offset = (i ? (long double)i * numerator[i - 1] : 0) +
                                   (i < count ? (long double)(count - i) * numerator[i] : 0);
        uv.poles.push_back({double((reverse_target ? right : left) / weight),
                            double(offset / weight), 0});
        uv.weights.push_back(double(weight / count));
      }
      const auto map = bspline_curve(std::move(uv));
      if (!map || max_verification_visits <= result.verification_visits) {
        return {};
      }
      const auto proof = check_parameter_curve(
          rim.spatial, *map, *supports[1 - side], rim.edge, tolerance, nullptr, nullptr,
          max_verification_visits - result.verification_visits);
      result.verification_visits += proof.visited;
      if (proof.status != ParameterCurveStatus::Verified) {
        return {};
      }
      SplinePlaneSectionCurves sections;
      sections.discovery.status = SplinePlaneStatus::Complete;
      sections.discovery.state = SplinePlaneSectionState::Diagonal;
      sections.curves.push_back({{0, 1}, false, rim.spatial, {rim.map, *map}});
      std::vector<Crossing> target_hits;
      const auto &target_trim = trims[1 - side]->trim;
      const auto &section = sections.curves.front();
      // The common monotone profile puts all contacts with the two
      // longitudinal sides at a stored section endpoint. Verify directly
      // on every original segment, including edges split by the planar pass.
      for (int end : {0, 1}) {
        const int u = reverse_target ? 1 - end : end;
        const size_t row = u ? count - 1 : 0;
        const Vec3 point = rim.spatial.spline->poles[end ? count - 1 : 0];
        const double start = other.poles[row][target_axis];
        const double finish = other.poles[count + row][target_axis];
        const auto [low, high] = std::minmax(start, finish);
        if (point[target_axis] < low || high < point[target_axis]) {
          continue;
        }
        const size_t previous = target_hits.size();
        for (const TrimBorder &border : target_trim.borders) {
          work.visit();
          const Vec3 start = evaluate(border.map, border.edge.start);
          const Vec3 finish = evaluate(border.map, border.edge.end);
          if (start.x != u || finish.x != u || border.spatial.kind != CurveKind::Line) {
            continue;
          }
          bool at_vertex = false;
          for (const double t : {border.edge.start, border.edge.end}) {
            if (const Id vertex = exact_saved_line_endpoint(
                    source, border.edge, border.spatial, t, point, tolerance, work))
            {
              target_hits.push_back({double(end), {border.edge.id, t}, false, std::nullopt,
                                     point, vertex});
              at_vertex = true;
            }
          }
          if (!at_vertex) {
            if (const auto hit = detail::exact_line_point_parameter(
                    border.spatial, border.edge, point, tolerance))
            {
              target_hits.push_back({double(end), {border.edge.id, hit->parameter, hit->rounded},
                                     false, std::nullopt, point});
            }
          }
        }
        if (target_hits.size() == previous) {
          return {};
        }
      }
      const std::array clears_axial_rim{at_or_above_start, at_or_below_end};
      for (int end : {0, 1}) {
        // Positive rational weights keep the open section on the same side
        // of this rim. The all-zero case was handled as an original rim.
        if (clears_axial_rim[end]) {
          continue;
        }
        const auto &border = target_trim.borders[trims[1 - side]->sweep_ends[end]];
        cut_spline_chart_border(source, *supports[1 - side], nullptr, nullptr, border, section,
                                *map, rim.edge, tolerance, work, target_hits, nullptr);
      }
      auto policy = options;
      policy.max_junction_visits = work.predicates;
      policy.max_events -= result.events.size();
      const auto clipped = clip_spline_sections(source, {faces[side], faces[1 - side]},
                                               {supports[side], supports[1 - side]},
                                               {&charts[side], &charts[1 - side]},
                                               sections, policy, max_cuts - result.cuts.size(),
                                               false, {nullptr, &target_hits, nullptr, rim.edge.id});
      work.visit(clipped.junction_visits);
      const Id base = Id(result.events.size());
      for (auto event : clipped.events) {
        event.id += base;
        result.events.push_back(std::move(event));
      }
      for (auto cut : clipped.cuts) {
        cut.id = Id(result.cuts.size() + 1);
        cut.first_event += base;
        cut.last_event += base;
        result.cuts.push_back(std::move(cut));
      }
      resolved_crossing = true;
      if (!parallel) {
        return result;
      }
    }
  }
  return resolved_crossing ? std::optional(std::move(result)) : std::nullopt;
}

struct SplineTrimSpan {
  std::array<size_t, 2> index;
  SurfaceDomain domain;
};

template<typename Contains>
std::vector<SplineTrimSpan> containing_spline_trim_spans(const RationalBSplineSurface &spline,
                                                       Vec3 sample,
                                                       const Contains &contains)
{
  const std::array knots{&spline.u_knots, &spline.v_knots};
  const std::array degree{spline.u_degree, spline.v_degree};
  const std::array count{spline.u_count, spline.v_count};
  std::array<std::vector<size_t>, 2> spans;
  for (int axis = 0; axis < 2; ++axis) {
    const auto begin = knots[axis]->begin() + degree[axis];
    const auto end = knots[axis]->begin() + count[axis] + 1;
    if (!std::isfinite(sample[axis]) || sample[axis] < *begin || sample[axis] > *(end - 1)) {
      return {};
    }
    const auto copies = std::equal_range(begin, end, sample[axis]);
    if (copies.first != begin) {
      spans[axis].push_back(copies.first - knots[axis]->begin() - 1);
    }
    if (copies.first != copies.second && copies.second != end) {
      spans[axis].push_back(copies.second - knots[axis]->begin() - 1);
    }
  }
  std::vector<SplineTrimSpan> result;
  for (size_t u : spans[0]) {
    for (size_t v : spans[1]) {
      const SurfaceDomain domain{{spline.u_knots[u], spline.v_knots[v]},
                                 {spline.u_knots[u + 1], spline.v_knots[v + 1]}};
      if (contains(domain)) {
        result.push_back({{u, v}, domain});
      }
    }
  }
  return result;
}

size_t spline_trim_span_pole(const RationalBSplineSurface &spline,
                             const SplineTrimSpan &span,
                             int u,
                             int v)
{
  return (span.index[1] - spline.v_degree + v) * spline.u_count +
         span.index[0] - spline.u_degree + u;
}

/** Non-rim controls are strictly to one side of the plane, except controls
 * on an exact collapsed row whose point is already on the common rim.
 * Positive B-spline weights confine all contact to the rim's spatial image. */
bool opposite_spline_span_hulls(const RationalBSplineSurface &spline,
                                const SplineTrimSpan &lower,
                                const SplineTrimSpan &upper,
                                int fixed,
                                ClipWork &work)
{
  const std::array knots{&spline.u_knots, &spline.v_knots};
  const std::array degree{spline.u_degree, spline.v_degree};
  if ((*knots[fixed])[lower.index[fixed] + degree[fixed]] != lower.domain.max[fixed] ||
      (*knots[fixed])[upper.index[fixed] - degree[fixed] + 1] != upper.domain.min[fixed])
  {
    return false;
  }
  const auto pole = [&](const SplineTrimSpan &span, int u, int v) {
    return spline.poles[spline_trim_span_pole(spline, span, u, v)];
  };
  const auto rim_pole = [&](int along) {
    return fixed == 0 ? pole(lower, degree[0], along) : pole(lower, along, degree[1]);
  };
  const Vec3 origin = rim_pole(0);
  const auto collapsed_ends = [&](const SplineTrimSpan &span, int rim) {
    const int along = 1 - fixed;
    const size_t span_index = span.index[along];
    const auto &axis_knots = *knots[along];
    const auto at = [&](int radial, int angular) {
      return fixed == 0 ? pole(span, radial, angular) : pole(span, angular, radial);
    };
    std::array<bool, 2> collapsed{
        axis_knots[span_index - degree[along] + 1] == span.domain.min[along],
        axis_knots[span_index + degree[along]] == span.domain.max[along]};
    for (int end = 0; end < 2; ++end) {
      const int angular = end ? degree[along] : 0;
      const Vec3 apex = at(rim, angular);
      for (int i = 0; i <= degree[fixed] && collapsed[end]; ++i) {
        work.visit();
        collapsed[end] = at(i, angular) == apex;
      }
    }
    return collapsed;
  };
  const auto lower_collapsed = collapsed_ends(lower, degree[fixed]);
  const auto upper_collapsed = collapsed_ends(upper, 0);
  const auto opposite = [&](const auto &plane_side) {
    const auto side =
        [&](const SplineTrimSpan &span, int rim, const std::array<bool, 2> &collapsed) {
          const int along = 1 - fixed;
          int sign = 0;
          for (int v = 0; v <= degree[1]; ++v) {
            for (int u = 0; u <= degree[0]; ++u) {
              work.visit();
              const int next = plane_side(pole(span, u, v));
              if ((fixed ? v : u) == rim) {
                if (next != 0) {
                  return 0;
                }
              }
              else {
                const int along_index = fixed == 0 ? v : u;
                if (!next && ((along_index == 0 && collapsed[0]) ||
                              (along_index == degree[along] && collapsed[1])))
                {
                  continue;
                }
                if (!next || (sign && sign != next)) {
                  return 0;
                }
                sign = next;
              }
            }
          }
          return sign;
        };
    const int sign = side(lower, degree[fixed], lower_collapsed);
    return sign && side(upper, 0, upper_collapsed) == -sign;
  };
  for (int axis = 0; axis < 3; ++axis) {
    if (opposite([&](Vec3 p) { return (p[axis] > origin[axis]) - (p[axis] < origin[axis]); })) {
      return true;
    }
  }

  // Use original control-point differences for an oblique supporting
  // plane. A rounded normal could move its own rim to either side.
  using ExactVector = std::array<Expansion, 3>;
  const auto displacement = [&](Vec3 p) {
    ExactVector result;
    for (int j = 0; j < 3; ++j) {
      work.visit();
      auto difference = detail::exact::product_sum({{p[j]}, {-origin[j]}});
      require(bool(difference), "Spline rim displacement exceeded exact arithmetic");
      result[j] = std::move(*difference);
    }
    return result;
  };
  const auto vector_product = [&](const ExactVector &x, const ExactVector &y) {
    ExactVector result;
    for (int axis = 0; axis < 3; ++axis) {
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      result[axis] = {0};
      accumulate_product(result[axis], x[j], y[k], 1, work);
      accumulate_product(result[axis], x[k], y[j], -1, work);
    }
    return result;
  };
  const auto nonzero = [](const ExactVector &vector) {
    return std::ranges::any_of(vector, [](const Expansion &value) { return value.back() != 0; });
  };
  int next = 1;
  while (next <= degree[1 - fixed] && rim_pole(next) == origin) {
    work.visit();
    ++next;
  }
  if (next > degree[1 - fixed]) {
    return false;
  }
  const ExactVector line = displacement(rim_pole(next));
  const auto opposite_normal = [&](const ExactVector &normal) {
    return opposite([&](Vec3 point) {
      const auto basis = displacement(point);
      Expansion height{0};
      for (int j = 0; j < 3; ++j) {
        accumulate_product(height, normal[j], basis[j], 1, work);
      }
      return (height.back() > 0) - (height.back() < 0);
    });
  };
  for (int along = next + 1; along <= degree[1 - fixed]; ++along) {
    const auto normal = vector_product(line, displacement(rim_pole(along)));
    if (nonzero(normal)) {
      return opposite_normal(normal);
    }
  }
  // A straight rim admits several supporting-plane directions.
  for (int axis = 0; axis < 3; ++axis) {
    ExactVector tangent{Expansion{0}, Expansion{0}, Expansion{0}};
    tangent[axis] = {1};
    const auto normal = vector_product(line, tangent);
    if (nonzero(normal) && opposite_normal(normal)) {
      return true;
    }
  }
  return false;
}

struct SplineTrimRelation {
  bool rim_only = false;
  int shifted_operand = 0;
  int axis = 0;
  double offset = 0;
};

bool duplicate_span_rim(const RationalBSplineSurface &spline,
                        const SplineTrimSpan &first,
                        const SplineTrimSpan &second,
                        int fixed,
                        ClipWork &work)
{
  const std::array degree{spline.u_degree, spline.v_degree};
  const auto index = [&](const SplineTrimSpan &span, int rim, int along) {
    return fixed == 0 ? spline_trim_span_pole(spline, span, rim, along) :
                        spline_trim_span_pole(spline, span, along, rim);
  };
  for (int along = 0; along <= degree[1 - fixed]; ++along) {
    work.visit();
    const size_t a = index(first, degree[fixed], along);
    const size_t b = index(second, 0, along);
    if (spline.poles[a] != spline.poles[b] || spline.weights[a] != spline.weights[b]) {
      return false;
    }
  }
  return true;
}

/** A nondegenerate rational quadratic rim in a planar projection separates
 * two clamped spans if their projected implicit signs are strict and opposite
 * everywhere off the rim. This also works when both spans bend to the same
 * side of the rim's spatial plane. */
bool opposite_spline_spans_at_projected_conic(const RationalBSplineSurface &spline,
                                             const SplineTrimSpan &lower,
                                             const SplineTrimSpan &upper,
                                             int fixed,
                                             ClipWork &work)
{
  const int along = 1 - fixed;
  const std::array degrees{spline.u_degree, spline.v_degree};
  const int depth = degrees[fixed];
  if (degrees[along] != 2 || depth > detail::max_exact_spline_degree) {
    return false;
  }
  const std::array knots{&spline.u_knots, &spline.v_knots};
  for (const SplineTrimSpan *span : {&lower, &upper}) {
    for (int axis = 0; axis < 2; ++axis) {
      const size_t index = span->index[axis];
      if ((*knots[axis])[index - degrees[axis] + 1] != span->domain.min[axis] ||
          (*knots[axis])[index + degrees[axis]] != span->domain.max[axis])
      {
        return false;
      }
    }
  }
  if (!duplicate_span_rim(spline, lower, upper, fixed, work)) {
    return false;
  }
  const auto pole_index = [&](const SplineTrimSpan &span, int across, int i) {
    return fixed == 0 ? spline_trim_span_pole(spline, span, across, i) :
                        spline_trim_span_pole(spline, span, i, across);
  };
  const std::array rim{pole_index(lower, depth, 0),
                       pole_index(lower, depth, 1),
                       pole_index(lower, depth, 2)};
  const auto projected_area = [&](Vec3 a, Vec3 b, Vec3 p, const PlaneProjection projection) {
    work.visit();
    a = projection.project(a);
    b = projection.project(b);
    p = projection.project(p);
    auto area = detail::exact::product_sum({{a.x, b.y}, {-a.y, b.x}, {-a.x, p.y},
                                            {a.y, p.x}, {-p.x, b.y}, {p.y, b.x}});
    require(bool(area), "Projected rim incidence exceeded exact arithmetic");
    return std::move(*area);
  };
  // Unnormalized projected barycentric coordinates L0,L1,L2 obey
  // w0*w2*L1² = 4*w1²*L0*L2 on the rim. Noncollinearity also makes
  // its parameter injective because L2/L0 is strictly increasing.
  const auto span_side = [&](const SplineTrimSpan &span, bool rim_at_end,
                             PlaneProjection projection) {
    struct Coefficient {
      Expansion middle_start, middle_end, first, last;
    };
    std::vector<Coefficient> poles;
    poles.reserve(3 * (depth + 1));
    const auto scale = [&](const Expansion &source, long double weight) {
      Expansion result;
      require(detail::exact::accumulate_scaled(result, source, weight),
              "Projected rim weight exceeded exact arithmetic");
      return result;
    };
    for (int u = 0; u <= depth; ++u) {
      for (int v = 0; v < 3; ++v) {
        const size_t index = pole_index(span, u, v);
        const auto barycentric = [&](int i) {
          const auto area = projected_area(spline.poles[rim[(i + 1) % 3]],
                                            spline.poles[rim[(i + 2) % 3]],
                                            spline.poles[index],
                                            projection);
          // Absorb the positive binomial factors of each Bernstein basis
          // function. Only the signs of the convolution coefficients matter.
          return scale(scale(area, spline.weights[index]), binomial(depth, u) * binomial(2, v));
        };
        const Expansion middle = barycentric(1);
        const long double double_weight = 2.L * spline.weights[rim[1]];
        poles.push_back({scale(middle, spline.weights[rim[0]]),
                         scale(middle, spline.weights[rim[2]]),
                         scale(barycentric(0), double_weight),
                         scale(barycentric(2), double_weight)});
      }
    }

    const int last = 2 * depth;
    std::vector<std::array<Expansion, 5>> product(last + 1);
    for (size_t i = 0; i < poles.size(); ++i) {
      for (size_t j = 0; j < poles.size(); ++j) {
        Expansion &value = product[i / 3 + j / 3][i % 3 + j % 3];
        accumulate_product(value, poles[i].middle_start, poles[j].middle_end, 1, work);
        accumulate_product(value, poles[i].first, poles[j].last, -1, work);
      }
    }
    const auto sign = [](const Expansion &value) {
      return value.empty() ? 0 : (value.back() > 0) - (value.back() < 0);
    };
    const auto &far = product[rim_at_end ? 0 : last];
    const int side = sign(far.front());
    if (!side || sign(far.back()) != side) {
      return 0;
    }
    for (int u = 0; u <= last; ++u) {
      for (const Expansion &value : product[u]) {
        const int next = sign(value);
        if (next && (next != side || u == (rim_at_end ? last : 0))) {
          return 0;
        }
      }
    }
    // Same-signed coefficients and strict corners opposite the rim make
    // the sign strict in the interior and on every other open side.
    return side;
  };
  for (int omitted = 0; omitted < 3; ++omitted) {
    const PlaneProjection projection{omitted};
    if (projected_area(spline.poles[rim[0]], spline.poles[rim[1]], spline.poles[rim[2]],
                       projection).back() == 0)
    {
      continue;
    }
    const int lower_side = span_side(lower, true, projection);
    if (lower_side && lower_side == -span_side(upper, false, projection)) {
      return true;
    }
  }
  return false;
}

/** Two trims in one regular knot rectangle share one injective chart. For
 * adjacent rectangles with opposite control hulls, only the common isocurve
 * needs an injective image. An exact repeated control row also covers a wrap. */
std::optional<SplineTrimRelation> shared_spline_trim_projection(
    const RationalBSplineSurface &spline, const std::array<FaceTrim, 2> &trims, ClipWork &work)
{
  const auto find_spans = [&](const FaceTrim &trim) -> std::vector<SplineTrimSpan> {
    if (trim.borders.empty()) {
      return {};
    }
    const TrimBorder &first = trim.borders.front();
    const Vec3 sample = evaluate(first.map, std::midpoint(first.edge.start, first.edge.end));
    return containing_spline_trim_spans(spline, sample, [&](const SurfaceDomain &domain) {
      return std::ranges::all_of(trim.borders, [&](const TrimBorder &border) {
        work.visit();
        if (border.map.spline) {
          work.visit(border.map.spline->poles.size());
        }
        return spline_trim_in_chart_with_work(border.map, border.edge, domain, work);
      });
    });
  };
  const auto left = find_spans(trims[0]);
  const auto right = find_spans(trims[1]);
  for (const SplineTrimSpan &a : left) {
    for (const SplineTrimSpan &b : right) {
      work.visit();
      const auto injective_interior = [&](const SplineTrimSpan &span) {
        return detail::prove_collapsed_spline_projection(spline, span.domain, work.predicates) ||
               prove_regular_spline_projection(spline, span.domain, work.predicates);
      };
      if (a.index == b.index && injective_interior(a)) {
        return SplineTrimRelation{};
      }
      for (int fixed = 0; fixed < 2; ++fixed) {
        if (a.index[1 - fixed] != b.index[1 - fixed]) {
          continue;
        }
        for (const bool swapped : {false, true}) {
          const auto &end = swapped ? b : a, &begin = swapped ? a : b;
          const double hi = end.domain.max[fixed], lo = begin.domain.min[fixed];
          const double offset = lo - hi;
          if (product_sum_sign({{hi}, {offset}, {-lo}}) != 0 ||
              (offset != 0 && !duplicate_span_rim(spline, end, begin, fixed, work)))
          {
            continue;
          }
          const bool planar_separation =
              opposite_spline_span_hulls(spline, end, begin, fixed, work) && injective_interior(end);
          if (!planar_separation &&
              !opposite_spline_spans_at_projected_conic(spline, end, begin, fixed, work))
          {
            continue;
          }
          return SplineTrimRelation{true, int(swapped), fixed, offset};
        }
      }
    }
  }
  return std::nullopt;
}

/** Compare the wrap's seams in one UV coordinate system without rounding
 * the stored map coefficients or changing the spatial curves and topology. */
bool shift_spline_trim_chart(FaceTrim &trim, int axis, double offset, ClipWork &work)
{
  const auto translate = [&](Vec3 &point) {
    work.visit();
    const double shifted = point[axis] + offset;
    if (product_sum_sign({{point[axis]}, {offset}, {-shifted}}) != 0) {
      return false;
    }
    point[axis] = shifted;
    return true;
  };
  for (TrimBorder &border : trim.borders) {
    if (border.map.kind == CurveKind::Line) {
      if (!translate(border.map.origin)) {
        return false;
      }
    }
    else if (border.map.kind == CurveKind::BSpline) {
      auto data = std::make_shared<RationalBSplineCurve>(*border.map.spline);
      if (!std::ranges::all_of(data->poles, translate)) {
        return false;
      }
      border.map.spline = std::move(data);
    }
    else {
      return false;
    }
  }
  return true;
}

/** Compare two trims in their common injective chart. When the borders
 * have no unaccounted crossings, reuse the native arcs inside the other trim. */
bool collect_spline_chart_interfaces(const Model &source,
                                     const std::array<const Face *, 2> &faces,
                                     const std::array<const Surface *, 2> &supports,
                                     const std::array<SurfaceDomain, 2> &charts,
                                     const BoundaryPlaneOptions &options,
                                     ClipWork &work,
                                     size_t max_cuts,
                                     detail::SplinePlaneFaceCuts &result)
{
  const auto &spline = *supports[0]->spline;
  const auto full = *spline_domain(spline);
  const SurfaceDomain whole{{full[0].min, full[1].min}, {full[0].max, full[1].max}};
  const bool regular = detail::axis_aligned_spline_sweep(*supports[0]).has_value() ||
                       prove_regular_spline_projection(spline, whole, work.predicates);
  size_t edges_left = options.max_edges;
  const double tolerance = options.tolerance.distance;
  std::array trims{
      prepare_trim(source, *faces[0], *supports[0], &charts[0], edges_left, tolerance, work),
      prepare_trim(source, *faces[1], *supports[1], &charts[1], edges_left, tolerance, work)};
  std::optional<SplineTrimRelation> relation;
  if (!regular) {
    relation = shared_spline_trim_projection(spline, trims, work);
  }
  if (relation && relation->offset != 0 &&
      !shift_spline_trim_chart(
          trims[relation->shifted_operand], relation->axis, relation->offset, work))
  {
    return false;
  }
  if (!regular && !relation) {
    // Only bound the finite outlines if the whole chart could not prove
    // injectivity. Detailed saved trims can contain hundreds of spans.
    const auto left = expand_spline_trim_chart(*faces[0], trims[0], charts[0], work);
    const auto right = expand_spline_trim_chart(*faces[1], trims[1], charts[1], work);
    if (!left || !right) {
      return false;
    }
    SurfaceDomain domain = *left;
    for (int axis = 0; axis < 2; ++axis) {
      domain.min[axis] = std::min(domain.min[axis], right->min[axis]);
      domain.max[axis] = std::max(domain.max[axis], right->max[axis]);
    }
    if (!prove_regular_spline_projection(spline, domain, work.predicates)) {
      return false;
    }
  }

  // Comparisons below are in UV: a physical pole can have several
  // distinct corners. Give matching UV incidences a common temporary ID.
  struct PoleRow {
    int axis;
    double parameter;
    Vec3 point;
  };
  std::vector<PoleRow> pole_rows;
  for (int axis = 0; axis < 2; ++axis) {
    for (bool upper : {false, true}) {
      if (const auto pole = collapsed_spline_boundary(spline, axis, upper)) {
        pole_rows.push_back({axis, upper ? whole.max[axis] : whole.min[axis], *pole});
      }
    }
  }
  if (!pole_rows.empty()) {
    Id next_id = source.next_id;
    std::map<std::pair<Id, SurfaceUV>, Id> corners;
    const IdIndex<Vertex> vertices(source.vertices);
    for (FaceTrim &trim : trims) {
      for (TrimBorder &border : trim.borders) {
        for (int end = 0; end < 2; ++end) {
          work.visit();
          Id &id = border.edge.vertices[end];
          const Vec3 position = vertices.at(id)->position;
          const Vec3 uv = evaluate(border.map, end ? border.edge.end : border.edge.start);
          if (std::ranges::any_of(pole_rows, [&](const PoleRow &row) {
                return uv[row.axis] == row.parameter && position == row.point;
              }))
          {
            if (next_id == std::numeric_limits<Id>::max()) {
              return false;
            }
            const auto [where, inserted] = corners.try_emplace(
                std::pair{id, SurfaceUV{uv.x, uv.y}}, next_id);
            next_id += inserted;
            id = where->second;
          }
        }
      }
    }
  }

  std::set<Id> right_rims;
  for (const TrimBorder &rim : trims[1].borders) {
    right_rims.insert(rim.edge.id);
  }
  std::set<Id> common_spline_rims;
  for (const TrimBorder &rim : trims[0].borders) {
    if (rim.map.kind == CurveKind::BSpline && right_rims.contains(rim.edge.id)) {
      common_spline_rims.insert(rim.edge.id);
    }
  }
  const auto clear_borders = [&](const TrimBorder &a, const TrimBorder &b) {
    if (detail::fitted_uv_interiors_separate(a.map, a.edge, b.map, b.edge, work.predicates)) {
      return true;
    }
    // A previous curved cut can share a rim with the opposing region and
    // leave a narrow strip beside a different spline edge on this chart.
    return a.map.kind == CurveKind::BSpline && b.map.kind == CurveKind::BSpline &&
           (common_spline_rims.contains(a.edge.id) || common_spline_rims.contains(b.edge.id)) &&
           detail::fitted_uv_interiors_separate(a.map, a.edge, b.map, b.edge, work.predicates,
                                                /*compare_monotone_graphs=*/true);
  };
  for (const FaceTrim &trim : trims) {
    for (size_t i = 0; i < trim.borders.size(); ++i) {
      const auto &x = trim.borders[i];
      if (!detail::simple_fitted_uv(x.map, x.edge, work.predicates)) {
        return false;
      }
      for (size_t j = 0; j < i; ++j) {
        const auto &y = trim.borders[j];
        if (!clear_borders(x, y)) {
          return false;
        }
      }
    }
  }
  const auto &left = trims[0], &right = trims[1];
  /* Closing adjacent fits can round the two UV endpoints differently. For
   * larger discrepancies require an enclosure of the entire connecting box
   * on the original support at the very same native vertex. This proof is
   * unavailable across a pole, a shifted chart or a non-injective surface. */
  const auto same_corner = [&](const Vec3 p, const Vec3 q, const Id id) {
    bool equal_to_precision = true;
    SurfaceDomain box;
    for (int axis = 0; axis < 2; ++axis) {
      const double scale = std::max(std::abs(whole.min[axis]), std::abs(whole.max[axis]));
      const double unit = std::numeric_limits<double>::epsilon() * scale;
      if (!(std::abs(p[axis] - q[axis]) <= std::max(unit, uv_tolerance / 16))) {
        return false;
      }
      equal_to_precision &= std::abs(p[axis] - q[axis]) <= unit;
      box.min[axis] = std::min(p[axis], q[axis]);
      box.max[axis] = std::max(p[axis], q[axis]);
    }
    if (equal_to_precision) {
      return true;
    }
    if (!regular || relation || !pole_rows.empty()) {
      return false;
    }
    /* The interval evaluator requires positive width even on a domain edge. */
    for (int axis = 0; axis < 2; ++axis) {
      if (box.min[axis] == box.max[axis]) {
        box.min[axis] = std::nextafter(box.min[axis], whole.min[axis]);
        box.max[axis] = std::nextafter(box.max[axis], whole.max[axis]);
      }
    }
    work.visit(spline.poles.size());
    const Vertex *corner = vertex(source, id);
    const auto bounds = bound_surface(spline, box);
    return corner && bounds && bounds_near_vertex(*bounds, corner->position, tolerance / 16);
  };
  std::set<Id> shared;
  for (const TrimBorder &x : left.borders) {
    for (const TrimBorder &y : right.borders) {
      work.visit();
      if (x.edge.id == y.edge.id) {
        // Each saved map was checked against the same native edge in the
        // same injective chart. Closing the adjacent trims can round a
        // clamped endpoint at the scale of the chart coordinates.
        const auto equivalent = [&]() {
          if (detail::same_curve_coefficients(x.map, y.map, work.predicates)) {
            return true;
          }
          if (!x.map.spline || !y.map.spline) {
            return false;
          }
          const auto &a = *x.map.spline, &b = *y.map.spline;
          work.visit(a.knots.size() + a.weights.size());
          const auto [start, end] = std::minmax(x.edge.start, x.edge.end);
          if (a.degree != b.degree || a.poles.size() != b.poles.size() ||
              a.knots != b.knots || a.weights != b.weights ||
              a.knots.front() != start || a.knots[a.degree] != start ||
              a.knots.back() != end || a.knots[a.poles.size()] != end)
          {
            return false;
          }
          for (size_t i = 0; i < a.poles.size(); ++i) {
            work.visit();
            if (a.poles[i] == b.poles[i]) {
              continue;
            }
            if (i != 0 && i + 1 != a.poles.size()) {
              return false;
            }
            if (a.poles[i].z != b.poles[i].z) {
              return false;
            }
            const Id id = vertex_at_trim_end(x.edge, i == 0 ? start : end);
            if (!same_corner(a.poles[i], b.poles[i], id)) {
              return false;
            }
          }
          return true;
        };
        if (!equivalent()) {
          return false;
        }
        shared.insert(x.edge.id);
      }
    }
  }
  /* A split may close the UV loops at different roundings of one seam vertex.
   * In an injective chart, prove separation of the original spatial borders
   * using strictly opposite half-spaces through that exact common endpoint. */
  const auto consecutive = [&](const TrimBorder &x, const TrimBorder &y) {
    if (!regular || shared.empty()) {
      return false;
    }
    Id v = 0;
    for (const Id id : x.edge.vertices) {
      if (id == y.edge.vertices[0] || id == y.edge.vertices[1]) {
        if (v) {
          return false;
        }
        v = id;
      }
    }
    if (!v) {
      return false;
    }
    const auto at = [v](const TrimBorder &r) {
      return r.edge.vertices[0] == v ? r.edge.start : r.edge.end;
    };
    const Vec3 p = evaluate(x.map, at(x)), q = evaluate(y.map, at(y));
    if (!same_corner(p, q, v)) {
      return false;
    }
    bool seam_vertex = false;
    for (const TrimBorder &rim : left.borders) {
      work.visit();
      if (shared.contains(rim.edge.id) &&
          (rim.edge.vertices[0] == v || rim.edge.vertices[1] == v))
      {
        seam_vertex = true;
        break;
      }
    }
    if (!seam_vertex) {
      return false;
    }
    const bool common_line = x.spatial.kind == CurveKind::Line &&
                             y.spatial.kind == CurveKind::Line && at(x) == at(y) &&
                             x.spatial.origin == y.spatial.origin && x.spatial.u == y.spatial.u;
    const Vec3 point = evaluate(x.spatial, at(x));
    if (!common_line && (!exact_point(x.spatial, at(x), point, work) ||
                         !exact_point(y.spatial, at(y), point, work)))
    {
      return false;
    }
    const auto side = [&](const TrimBorder &rim, int axis) {
      const double t = at(rim);
      const double other = t == rim.edge.start ? rim.edge.end : rim.edge.start;
      if (rim.spatial.kind == CurveKind::Line) {
        const double d = rim.spatial.u[axis];
        return d == 0 || other == t ? 0 : ((d > 0) == (other > t) ? 1 : -1);
      }
      if (!rim.spatial.spline) {
        return 0;
      }
      const auto &curve = *rim.spatial.spline;
      const bool first = t == curve.knots.front() && t == curve.knots[curve.degree];
      if (!first && !(t == curve.knots.back() && t == curve.knots[curve.poles.size()])) {
        return 0;
      }
      int sign = 0;
      for (size_t i = 1; i < curve.poles.size(); ++i) {
        work.visit();
        const double value = curve.poles[first ? i : curve.poles.size() - 1 - i][axis];
        const int current = (value > point[axis]) - (value < point[axis]);
        if (!current || (sign && sign != current)) {
          return 0;
        }
        sign = current;
      }
      return sign;
    };
    for (const int axis : {0, 1, 2}) {
      const int sign = side(x, axis);
      if (sign && sign == -side(y, axis)) {
        return true;
      }
    }
    return false;
  };
  /* Both outlines were independently checked for self-intersection. A common edge
   * has already been tested against every other edge on each side, using its own
   * closed UV endpoints. Comparing the clamped copy from the other side would mix
   * two different roundings of the same endpoint. */
  for (const TrimBorder &x : left.borders) {
    if (shared.contains(x.edge.id)) {
      continue;
    }
    for (const TrimBorder &y : right.borders) {
      work.visit();
      if (shared.contains(y.edge.id)) {
        continue;
      }
      if (!detail::affine_uv_border_separates(x.map, x.edge, y.map, y.edge, work.predicates) &&
          !consecutive(x, y) && !clear_borders(x, y))
      {
        return false;
      }
    }
  }
  if (relation && relation->rim_only) {
    // The strict half-spaces already exclude interior overlap. Border tests
    // above proved that the only possible contacts use the existing topology.
    return true;
  }
  // The open arcs have no other crossings. Test one point of each
  // to decide whether the opposite face needs that native border as a cut.
  const IdIndex<Vertex> vertices(source.vertices);
  std::array<bool, 2> has_exclusive_rim{};
  detail::SplinePlaneFaceCuts overlapping;
  for (int side = 0; side < 2; ++side) {
    const auto &own = trims[side], &other = trims[1 - side];
    for (const TrimBorder &rim : own.borders) {
      work.visit();
      if (shared.contains(rim.edge.id)) {
        continue;
      }
      const Vec3 uv = evaluate(rim.map, std::midpoint(rim.edge.start, rim.edge.end));
      if (!work.predicates) {
        return false;
      }
      const auto state = other.classifier.classify({uv.x, uv.y}, uv_tolerance, work.predicates);
      work.predicates -= state.visited;
      if (state.status != UVArrangementStatus::Success) {
        return false;
      }
      has_exclusive_rim[side] = true;
      if (!state.inside) {
        continue;
      }
      // Only forward maps in the original common chart. The relation may
      // otherwise have shifted the working maps for a periodic contact.
      if (!regular || relation || !rim.original || !rim.original->parameter_curve ||
          overlapping.cuts.size() >= max_cuts || overlapping.events.size() + 2 > options.max_events)
      {
        return false;
      }
      const Edge &edge = rim.edge;
      const Id first = Id(overlapping.events.size() + 1), last = first + 1;
      for (int end = 0; end < 2; ++end) {
        const Vertex &point = *vertices.at(edge.vertices[end]);
        overlapping.events.push_back(
            {first + end, point.position, {{edge.id, end_parameter(edge, end)}}, point.id});
      }
      const Coedge &use = *rim.original;
      overlapping.cuts.push_back(
          {Id(overlapping.cuts.size() + 1),
           rim.spatial, edge.start, edge.end, first, last,
           {{faces[side]->id, use.reversed, use.parameter_curve, use.parameter_tolerance, true},
            {faces[1 - side]->id, false, use.parameter_curve, use.parameter_tolerance}},
           edge.id});
    }
  }
  if (!has_exclusive_rim[0] || !has_exclusive_rim[1]) {
    return false;
  }
  result = std::move(overlapping);

  return true;
}

struct SplineBoundaryLine {
  int axis;
  bool upper;
  double coordinate;
  Vec3 direction;
};

/** Find strict control-hull half-spaces whose only equality set is a
 * straight rim of a single span containing the complete finite face. */
std::vector<SplineBoundaryLine> spline_boundary_lines(const Model &source,
                                                       const Face &face,
                                                       const RationalBSplineSurface &spline,
                                                       ClipWork &work)
{
  if (face.outer.empty() || !face.outer.front().parameter_curve) {
    return {};
  }
  const Edge &first_edge = *edge(source, face.outer.front().edge);
  const Vec3 sample = evaluate(*face.outer.front().parameter_curve,
                               std::midpoint(first_edge.start, first_edge.end));
  const std::array degree{spline.u_degree, spline.v_degree};
  const std::array knots{&spline.u_knots, &spline.v_knots};
  const auto inside = [&](const SurfaceDomain &box, const auto &loop) {
    for (const Coedge &use : loop) {
      work.visit();
      if (!use.parameter_curve) {
        return false;
      }
      const Curve &map = *use.parameter_curve;
      if (map.kind == CurveKind::BSpline) {
        work.visit(map.spline->poles.size());
        // Positive weights and a contained control hull suffice even for
        // fitted trims. Decline to classify a broader trimmed chart here.
        if (std::ranges::any_of(map.spline->poles, [&](Vec3 p) {
              return p.x < box.min[0] || box.max[0] < p.x ||
                     p.y < box.min[1] || box.max[1] < p.y;
            }))
        {
          return false;
        }
      }
      else if (map.kind != CurveKind::Line ||
               !detail::spline_trim_in_chart(map, *edge(source, use.edge), box))
      {
        return false;
      }
    }
    return true;
  };
  const auto exact_difference = [&](Vec3 end, Vec3 start) -> std::optional<Vec3> {
    const Vec3 difference = end - start;
    for (int axis = 0; axis < 3; ++axis) {
      work.visit();
      if (product_sum_sign({{end[axis]}, {-start[axis]}, {-difference[axis]}}) != 0) {
        return {};
      }
    }
    return difference;
  };
  const auto spans = containing_spline_trim_spans(spline, sample, [&](const SurfaceDomain &box) {
    return inside(box, face.outer) &&
           std::ranges::all_of(face.holes, [&](const auto &loop) { return inside(box, loop); });
  });
  std::vector<SplineBoundaryLine> result;
  for (const SplineTrimSpan &span : spans) {
    const auto pole = [&](int u, int v) {
      return spline.poles[spline_trim_span_pole(spline, span, u, v)];
    };
    for (int fixed = 0; fixed < 2; ++fixed) {
      const int along = 1 - fixed;
      const auto &axis_knots = *knots[fixed];
      for (const bool high : {false, true}) {
        work.visit();
        const size_t k = span.index[fixed];
        const int d = degree[fixed];
        if (high ? axis_knots[k + d] != axis_knots[k + 1] :
                   axis_knots[k - d + 1] != axis_knots[k])
        {
          continue;
        }
        const int rim = high ? d : 0;
        const auto rim_pole = [&](int i) { return fixed == 0 ? pole(rim, i) : pole(i, rim); };
        const Vec3 origin = rim_pole(0);
        const auto direction = exact_difference(rim_pole(degree[along]), origin);
        if (!direction || *direction == Vec3{}) {
          continue;
        }
        bool straight = true;
        for (int i = 1; i < degree[along] && straight; ++i) {
          const auto delta = exact_difference(rim_pole(i), origin);
          straight &= bool(delta);
          for (int axis = 0; axis < 3 && straight; ++axis) {
            const int other = (axis + 1) % 3;
            straight &= product_sum_sign({{(*delta)[axis], (*direction)[other]},
                                            {-(*delta)[other], (*direction)[axis]}}) == 0;
          }
        }
        if (!straight) {
          continue;
        }
        for (int axis = 0; axis < 3; ++axis) {
          if ((*direction)[axis] != 0) {
            continue;
          }
          bool above = true, below = true;
          for (int j = 0; j <= degree[1]; ++j) {
            for (int i = 0; i <= degree[0]; ++i) {
              work.visit();
              if ((fixed == 0 ? i : j) != rim) {
                above &= pole(i, j)[axis] > origin[axis];
                below &= pole(i, j)[axis] < origin[axis];
              }
            }
          }
          if (above || below) {
            result.push_back({axis, below, origin[axis], *direction});
          }
        }
      }
    }
  }
  return result;
}

/** Opposite half-spaces meet only at their common plane. Two nonparallel
 * equality rims permit only a point there, so this pair has no cut interval. */
bool spline_faces_meet_at_most_at_one_point(const Model &source,
                                             const std::array<const Face *, 2> &faces,
                                             const std::array<const Surface *, 2> &supports,
                                             ClipWork &work)
{
  const auto first = spline_boundary_lines(source, *faces[0], *supports[0]->spline, work);
  if (first.empty()) {
    return false;
  }
  const auto second = spline_boundary_lines(source, *faces[1], *supports[1]->spline, work);
  for (const auto &a : first) {
    for (const auto &b : second) {
      work.visit();
      if (a.axis != b.axis || a.coordinate != b.coordinate || a.upper == b.upper) {
        continue;
      }
      const int x = (a.axis + 1) % 3, y = (a.axis + 2) % 3;
      const auto sign = product_sum_sign({{a.direction[x], b.direction[y]},
                                         {-a.direction[y], b.direction[x]}});
      if (sign && *sign) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace

detail::SplinePlaneFaceCuts detail::collect_spline_spline_face_cuts(
    const Model &source,
    const std::array<Id, 2> &ids,
    const std::array<SurfaceDomain, 2> &charts,
    BoundaryPlaneOptions options,
    size_t max_verification_visits,
    size_t max_cuts,
    size_t &remaining_surface_boxes,
    size_t max_fit_segments,
    const SplinePlanePairCache *plane_cache)
{
  const std::array faces{face(source, ids[0]), face(source, ids[1])};
  const std::array supports{faces[0] ? surface(source, faces[0]->surface) : nullptr,
                            faces[1] ? surface(source, faces[1]->surface) : nullptr};
  const double tolerance = options.tolerance.distance;
  require(supports[0] && supports[0]->kind == SurfaceKind::BSpline &&
              supports[1] && supports[1]->kind == SurfaceKind::BSpline &&
              std::isfinite(tolerance) && tolerance > 0 && options.max_edges &&
              options.max_edges <= 131072 && options.max_events && options.max_events <= 1000000 &&
              options.max_junction_visits && options.max_junction_visits <= 16777216 &&
              max_cuts <= 131072,
          "Invalid spline face pair or clipping policy");
  const size_t identity_allowance = std::min(options.max_junction_visits / 16, size_t(8192));
  size_t identity_work = identity_allowance;
  if (charts[0].min == charts[1].min && charts[0].max == charts[1].max &&
      shared_mapped_region(*faces[0], *supports[0], *faces[1], *supports[1], identity_work))
  {
    // A complete shared region already has one common boundary. Ownership
    // is resolved after reconstructing the two operands.
    SplinePlaneFaceCuts result;
    result.junction_visits = identity_allowance - identity_work;
    return result;
  }
  size_t separation_visits = identity_allowance - identity_work;
  options.max_junction_visits -= separation_visits;
  const auto sections = build_common_chart_spline_sections(
      *supports[0], *supports[1],
      {0, options.max_spline_visits, options.max_spline_coefficient_updates},
      tolerance, max_verification_visits);
  if (sections.discovery.status == SplinePlaneStatus::Unresolved) {
    const size_t chart_allowance = std::min(options.max_junction_visits / 32, size_t(8192));
    size_t chart_work = chart_allowance;
    const bool same_chart = detail::same_spline_chart_coefficients(
        *supports[0], *supports[1], chart_work);
    const size_t chart_visits = chart_allowance - chart_work;
    separation_visits += chart_visits;
    options.max_junction_visits -= chart_visits;
    // A saved trim can have hundreds of spans. Spend a larger share of
    // the existing budget only when the original charts agree exactly.
    const size_t allowance = same_chart ?
                                 std::min(options.max_junction_visits / 4, size_t(98304)) :
                                 std::min(options.max_junction_visits / 8, size_t(16384));
    ClipWork proof{0, 0, allowance};
    std::optional<SplinePlaneFaceCuts> known;
    try {
      known = collect_closed_spline_sweep_contacts(
          source, faces, supports, charts, options, plane_cache, proof);
      if (!known) {
        known = collect_coincident_spline_sweep_rims(
            source, faces, supports, charts, options,
            max_verification_visits - sections.verification_visits, max_cuts, proof);
      }
      if (!known && shared_perpendicular_spline_rims(source, faces, supports, charts, options, proof)) {
        known.emplace();
      }
      if (!known) {
        known = collect_crossing_spline_sweeps(
            source, faces, supports, charts, options,
            max_verification_visits - sections.verification_visits, max_cuts, proof);
      }
      if (!known) {
        known = collect_variable_spline_sweep_rim(
            source, faces, supports, charts, options,
            max_verification_visits - sections.verification_visits, max_cuts, proof);
      }
      if (!known && !same_chart) {
        known = collect_saved_perpendicular_ruling_rim(
            source, faces, supports, charts, options, max_cuts, proof);
      }
      if (!known && !same_chart) {
        known = collect_saved_parallel_ruling_rim(
            source, faces, supports, charts, options, max_cuts, proof);
      }
      if (!known &&
          (spline_patches_need_no_boundary_cuts(source, faces, supports, tolerance, proof.predicates) ||
           spline_sweep_projection_meets_only_at_existing_corners(
               source, faces, supports, proof.predicates)))
      {
        known.emplace();
      }
      if (!known && same_chart) {
        SplinePlaneFaceCuts interfaces;
        if (collect_spline_chart_interfaces(source, faces, supports, charts, options, proof,
                                            max_cuts, interfaces))
        {
          known = std::move(interfaces);
        }
      }
      if (!known && spline_faces_meet_at_most_at_one_point(source, faces, supports, proof)) {
        known.emplace();
      }
    }
    catch (const std::runtime_error &) {
      // An unavailable exact proof leaves the ordinary contour search in place.
    }
    const size_t visited = allowance - proof.predicates;
    separation_visits += visited;
    if (known) {
      known->spline_visits += sections.discovery.visited;
      known->spline_coefficient_updates += sections.discovery.coefficient_updates;
      known->junction_visits += separation_visits;
      known->verification_visits += sections.verification_visits;
      return std::move(*known);
    }
    options.max_junction_visits -= visited;
  }
  if (sections.discovery.status == SplinePlaneStatus::Unresolved && remaining_surface_boxes &&
      max_fit_segments && max_cuts && sections.verification_visits < max_verification_visits)
  {
    const size_t vertex_allowance = std::min(options.max_junction_visits / 16, size_t(512));
    size_t vertex_work = vertex_allowance;
    const bool common_vertex = have_a_common_trim_vertex(source, faces, vertex_work);
    separation_visits += vertex_allowance - vertex_work;
    options.max_junction_visits -= vertex_allowance - vertex_work;
    if ((options.prefer_finite_separation || common_vertex) &&
        remaining_surface_boxes >= 16 && options.max_junction_visits >= 64)
    {
      // Adjoining saved trims can stay close to a common corner down to
      // chart roundoff. Spend more depth there, while still requiring
      // strict clearance of every potential intersection.
      const size_t box_allowance = std::min(remaining_surface_boxes / 3,
                                            common_vertex ? size_t(16384) : size_t(8192));
      const size_t trim_allowance = std::min(
          options.max_junction_visits / (common_vertex ? 2 : 4), size_t(262144));
      size_t boxes = box_allowance;
      ClipWork work{0, 0, trim_allowance};
      const bool clear = prove_finite_spline_pair_separation(
          source, faces, supports, charts, options, boxes, work, common_vertex ? 128 : 64);
      remaining_surface_boxes -= box_allowance - boxes;
      const size_t clearance_visits = trim_allowance - work.predicates;
      separation_visits += clearance_visits;
      options.max_junction_visits -= clearance_visits;
      if (clear) {
        SplinePlaneFaceCuts result;
        result.spline_visits = sections.discovery.visited;
        result.spline_coefficient_updates = sections.discovery.coefficient_updates;
        result.junction_visits = separation_visits;
        return result;
      }
    }
    PlanarQuadricGraphOptions fit_options;
    fit_options.discovery = options;
    fit_options.discovery.max_spline_visits -= sections.discovery.visited;
    fit_options.discovery.max_spline_coefficient_updates -= sections.discovery.coefficient_updates;
    fit_options.max_map_segments = max_fit_segments;
    fit_options.max_intervals = max_cuts;
    size_t fitting_work = max_verification_visits - sections.verification_visits;
    // The trimmed path can reuse the planar cut's certified endpoint
    // before an unrestricted search spends the work budget at the rim.
    const bool variable_rulings = detail::axis_aligned_spline_ruling(*supports[0]) &&
                                  detail::axis_aligned_spline_ruling(*supports[1]) &&
                                  (!detail::axis_aligned_spline_sweep(*supports[0]) ||
                                   !detail::axis_aligned_spline_sweep(*supports[1]));
    const bool trim_first = options.prefer_trimmed_spline_contours || variable_rulings ||
                            parallel_spline_sweeps(
                                *supports[0]->spline, *supports[1]->spline, remaining_surface_boxes);
    std::optional<RegularSurfaceCuts> regular;
    if (trim_first) {
      const size_t allowance = remaining_surface_boxes - remaining_surface_boxes / 8;
      size_t attempt = allowance;
      regular = collect_open_spline_pair_section(
          source, faces, supports, charts, fit_options, attempt, fitting_work, plane_cache);
      remaining_surface_boxes -= allowance - attempt;
    }
    if (!regular) {
      regular = collect_surface_contours(
          source, ids, fit_options, remaining_surface_boxes, fitting_work, &charts);
    }
    if (!regular && !trim_first) {
      regular = collect_open_spline_pair_section(
          source, faces, supports, charts, fit_options, remaining_surface_boxes, fitting_work,
          plane_cache);
    }
    if (regular) {
      return {std::move(regular->events),
              std::move(regular->cuts),
              sections.discovery.visited + regular->spline_visits,
              sections.discovery.coefficient_updates + regular->spline_coefficient_updates,
              separation_visits + regular->junction_visits,
              max_verification_visits - fitting_work,
              regular->segments};
    }
  }
  if (sections.discovery.status == SplinePlaneStatus::Unresolved && !remaining_surface_boxes) {
    throw std::runtime_error("Curved spline section exhausted its box budget");
  }
  auto result = clip_spline_sections(
      source, faces, supports, {&charts[0], &charts[1]}, sections, options, max_cuts);
  result.junction_visits += separation_visits;
  return result;
}

std::optional<IntersectionGraphResult> build_spline_plane_face_graph(
    const Model &source, Id spline_face, Id plane_face, const SurfaceDomain &chart,
    BoundaryPlaneOptions options, std::string *error) try
{
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  const auto collected = detail::collect_spline_plane_face_cuts(
      source,spline_face,plane_face,chart,options,65536,131072);
  auto graph = build_intersection_graph(source,collected.events,collected.cuts,
                                        options.tolerance.distance,error,options.max_events);
  if (graph && error) error->clear();
  return graph;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}
}  // namespace blender::solid
