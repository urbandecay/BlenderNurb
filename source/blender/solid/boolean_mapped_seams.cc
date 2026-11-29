/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "analytic_operand_internal.hh"

#include "SOL_classify.hh"
#include "SOL_intersections.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "SOL_surface_search.hh"
#include "id_index.hh"
#include "line_plane_root.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>

namespace blender::solid::detail {
namespace {
struct FaceUse {
  size_t operand;
  const Face *face;
  const Surface *support;
  const std::optional<SurfaceDomain> *domain;
};

struct SeamUse {
  const FaceUse *face;
  const Coedge *coedge;
};

/** Refine a single polynomial cubic Bézier span, leaving the other spans
 * alone. Moving the common endpoint then changes only the two new pieces. */
std::optional<Curve> split_seam_span(
    const Curve &curve,
    const Edge &edge,
    double parameter,
    Vec3 endpoint,
    std::optional<double> displacement_limit)
{
  const RationalBSplineCurve &original = *curve.spline;
  const auto &knots = original.knots;
  const auto next = std::upper_bound(knots.begin(), knots.end(), parameter);
  const size_t span = size_t(next - knots.begin() - 1);
  if (original.degree != 3 || span < 3 || span >= original.poles.size() ||
      knots[span - 2] != knots[span] || knots[span + 3] != knots[span + 1] ||
      knots[span] < std::min(edge.start, edge.end) ||
      knots[span + 1] > std::max(edge.start, edge.end) || parameter <= knots[span] ||
      !std::all_of(
          original.weights.begin(),
          original.weights.end(),
          [&](double w) { return w == original.weights.front(); }))
  {
    return {};
  }

  const double t = (parameter - knots[span]) / (knots[span + 1] - knots[span]);
  if (!(0 < t && t < 1)) {
    return {};
  }
  const size_t i = span - 3;
  const Vec3 p = original.poles[i], q = original.poles[i + 1];
  const Vec3 r = original.poles[i + 2], s = original.poles[i + 3];
  const auto lerp = [t](Vec3 a, Vec3 b) { return a * (1 - t) + b * t; };
  const Vec3 a = lerp(p, q), b = lerp(q, r), c = lerp(r, s);
  const Vec3 d = lerp(a, b), e = lerp(b, c);
  // Reserve a rounding allowance for the split controls. The Bernstein
  // weights bound the added displacement everywhere by that of the endpoint.
  const double rounding = 128 * std::numeric_limits<double>::epsilon() *
                          std::max({1.0, length(p), length(q), length(r), length(s)});
  if (displacement_limit && !(length(lerp(d, e) - endpoint) + rounding <= *displacement_limit)) {
    return {};
  }
  const std::array poles{p, a, d, endpoint, e, c, s};
  RationalBSplineCurve spline = original;
  spline.poles.erase(spline.poles.begin() + i, spline.poles.begin() + i + 4);
  spline.poles.insert(spline.poles.begin() + i, poles.begin(), poles.end());
  spline.knots.insert(spline.knots.begin() + span + 1, 3, parameter);
  spline.weights.resize(spline.poles.size(), original.weights.front());
  auto result = bspline_curve(spline);
  if (result) {
    result->id = curve.id;
  }
  return result;
}

SurfacePatch joint_patch(const SeamUse &use, double parameter, const IdIndex<Curve> &curves)
{
  const Vec3 uv = evaluate(*use.coedge->parameter_curve, parameter);
  const auto &chart = *use.face->domain;
  SurfaceDomain box;
  for (int axis = 0; axis < 2; ++axis) {
    // Seed a local proof around the existing UV map. This box is never used
    // as a weld tolerance. The contraction must prove a root in its interior.
    const double radius = 32 * std::sqrt(std::numeric_limits<double>::epsilon()) *
                          std::max(1.0, std::abs(uv[axis]));
    box.min[axis] = chart ? std::max(chart->min[axis], uv[axis] - radius) : uv[axis] - radius;
    box.max[axis] = chart ? std::min(chart->max[axis], uv[axis] + radius) : uv[axis] + radius;
  }
  const Surface &support = *use.face->support;
  return {support,
          box,
          support.curve ? curves.at(support.curve) : nullptr,
          support.other_curve ? curves.at(support.other_curve) : nullptr};
}

struct SeamRoot {
  double parameter, lower, upper;
  bool tangent;
};

struct SeamCrossings {
  EdgePlaneState state;
  std::vector<SeamRoot> roots;
};

struct ConstraintCrossings {
  const Surface *support;
  SeamCrossings original;
  std::vector<size_t> adjusted;
};

bool same_crossings(const SeamCrossings &updated, const ConstraintCrossings &crossings)
{
  if (updated.roots.size() != crossings.original.roots.size() ||
      updated.state != crossings.original.state)
  {
    return false;
  }
  for (size_t i = 0; i < updated.roots.size(); ++i) {
    const auto &root = updated.roots[i], &old = crossings.original.roots[i];
    if (root.tangent != old.tangent) {
      return false;
    }
    if (crossings.support->kind == SurfaceKind::Plane &&
        std::binary_search(crossings.adjusted.begin(), crossings.adjusted.end(), i))
    {
      if (root.lower != old.parameter || root.upper != old.parameter) {
        return false;
      }
    }
    else if (root.lower > old.upper || root.upper < old.lower) {
      return false;
    }
  }
  return true;
}
}  // namespace

std::optional<Model> refit_mapped_junctions(
    const Model &source,
    const std::array<std::span<const AnalyticFaceRegion>, 2> &groups,
    SurfaceKind constraint_kind,
    double tolerance)
{
  if (!(tolerance > 0 && std::isfinite(tolerance))) {
    return {};
  }
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Surface> supports(source.surfaces);
  const IdIndex<Curve> curves(source.curves);
  const IdIndex<Edge> edges(source.edges);
  std::map<Id, FaceUse> selected;
  std::array<std::map<Id, std::vector<const FaceUse *>>, 2> constraints;
  const bool plane_constraint = constraint_kind == SurfaceKind::Plane;
  for (size_t operand = 0; operand < groups.size(); ++operand) {
    for (const AnalyticFaceRegion &region : groups[operand]) {
      if (!faces.contains(region.face)) {
        return {};
      }
      const Face *face = faces.at(region.face);
      const Surface *support = supports.at(face->surface);
      const auto [item, inserted] = selected.emplace(
          face->id, FaceUse{operand, face, support, &region.domain});
      if (!inserted) {
        return {};
      }
      if (support->kind == constraint_kind) {
        constraints[operand][support->id].push_back(&item->second);
      }
    }
  }
  if (constraints[0].empty() && constraints[1].empty()) {
    return {};
  }

  std::map<Id, std::vector<SeamUse>> uses;
  for (const Face &face : source.faces) {
    const auto owner = selected.find(face.id);
    const FaceUse *entry = owner == selected.end() ? nullptr : &owner->second;
    const auto add_loop = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        const Curve &curve = *curves.at(edges.at(use.edge)->curve);
        if (curve.kind == CurveKind::BSpline && curve.spline && curve.spline->degree == 3) {
          uses[use.edge].push_back({entry, &use});
        }
      }
    };
    add_loop(face.outer);
    for (const auto &hole : face.holes) {
      add_loop(hole);
    }
  }
  std::map<Id, size_t> references;
  for (const Edge &edge : source.edges) {
    ++references[edge.curve];
  }
  for (const Surface &surface : source.surfaces) {
    if (surface.curve) {
      ++references[surface.curve];
    }
    if (surface.other_curve) {
      ++references[surface.other_curve];
    }
  }
  constexpr size_t max_constraint_tests = 4096;
  constexpr size_t max_root_proofs = 256;
  constexpr size_t max_coefficient_updates = 16777216;
  size_t constraint_tests = 0, root_proofs = 0, coefficient_updates = 0;
  const auto intersect = [&](const Curve &curve,
                             const Edge &edge,
                             const Surface &constraint,
                             bool nearest) -> std::optional<SeamCrossings> {
    const size_t available = max_coefficient_updates - coefficient_updates;
    if (plane_constraint) {
      SplinePlaneOptions options;
      options.distance_tolerance = tolerance;
      options.nearest_parameter = nearest;
      options.max_coefficient_updates = std::min(options.max_coefficient_updates, available);
      const auto hit = intersect_spline_plane(curve, edge, constraint, options);
      coefficient_updates += std::min(hit.coefficient_updates, options.max_coefficient_updates);
      if (hit.status != SplinePlaneStatus::Complete) {
        return {};
      }
      SeamCrossings result{hit.intersection.state, {}};
      for (const auto &root : hit.roots) {
        result.roots.push_back({root.parameter, root.lower, root.upper, root.tangent});
      }
      return result;
    }
    size_t work = std::min(size_t(65536), available);
    const auto roots = bound_spatial_quadric_roots(curve, edge, constraint, work);
    coefficient_updates += std::min(size_t(65536), available) - work;
    if (!roots) {
      return {};
    }
    SeamCrossings result{roots->empty() ? EdgePlaneState::Separated : EdgePlaneState::Points, {}};
    for (const auto &root : *roots) {
      result.roots.push_back({root.representative, root.parameter[0], root.parameter[1], false});
    }
    return result;
  };
  std::optional<Model> working;
  for (const auto &[edge_id, incident] : uses) {
    if (incident.size() != 2 || !incident[0].face || !incident[1].face ||
        incident[0].face->operand != incident[1].face->operand ||
        incident[0].face->support->id == incident[1].face->support->id ||
        std::any_of(incident.begin(), incident.end(), [](const SeamUse &use) {
          return (use.face->support->kind != SurfaceKind::Plane && !*use.face->domain) ||
                 !use.coedge->parameter_curve;
        }))
    {
      continue;
    }
    const Edge &edge = *edges.at(edge_id);
    const Curve &original = *curves.at(edge.curve);
    const auto flat = std::find_if(incident.begin(), incident.end(), [](const SeamUse &use) {
      return use.face->support->kind == SurfaceKind::Plane;
    });
    const bool planar_seam = flat != incident.end();
    const size_t curved_side = flat == incident.begin() ? 1 : 0;
    const bool two_spline_maps = std::all_of(incident.begin(), incident.end(), [](const SeamUse &use) {
      const Curve &map = *use.coedge->parameter_curve;
      const SurfaceKind kind = use.face->support->kind;
      return (kind == SurfaceKind::BSpline || kind == SurfaceKind::Cylinder) &&
             map.kind == CurveKind::BSpline && map.spline->degree == 3;
    });
    if (!plane_constraint && !two_spline_maps) {
      continue;
    }
    const bool refit_maps = planar_seam || two_spline_maps;
    // Keep the fitted space curve and its spline chart maps on the same native
    // parameter when a new cutting support crosses their saved seam.
    if (planar_seam && (incident[curved_side].face->support->kind != SurfaceKind::BSpline ||
                        !incident[curved_side].coedge->parameter_curve->spline))
    {
      continue;
    }
    const auto &opposite = constraints[1 - incident[0].face->operand];
    const double allowance = 0.5 * std::min({tolerance,
                                             incident[0].coedge->parameter_tolerance,
                                             incident[1].coedge->parameter_tolerance});
    Curve refit = original;
    std::array maps{*incident[0].coedge->parameter_curve, *incident[1].coedge->parameter_curve};
    std::vector<ConstraintCrossings> crossings;
    std::set<double> adjusted_spans;
    bool complete = true;
    for (const auto &[support_id, cutter_faces] : opposite) {
      const Surface &constraint = *supports.at(support_id);
      if (++constraint_tests > max_constraint_tests || coefficient_updates == max_coefficient_updates) {
        return {};
      }
      if (planar_seam) {
        // A parallel support creates no transverse junction on this seam.
        // Root finding against a coincident support could otherwise see
        // rounding in the fitted edge as many spurious crossings.
        Curve direction;
        direction.origin = constraint.origin;
        direction.u = flat->face->support->u;
        const bool first_parallel = exact::line_plane_sign(constraint, direction, 1) == 0;
        direction.u = flat->face->support->v;
        if (first_parallel && exact::line_plane_sign(constraint, direction, 1) == 0) {
          continue;
        }
      }
      auto original_crossings = intersect(original, edge, constraint, refit_maps);
      if (!original_crossings) {
        complete = false;
        break;
      }
      ConstraintCrossings hits{&constraint, std::move(*original_crossings), {}};
      for (size_t i = 0; i < hits.original.roots.size(); ++i) {
        const SeamRoot &root = hits.original.roots[i];
        if (root.tangent || root.parameter == edge.start || root.parameter == edge.end) {
          continue;
        }
        const auto &knots = original.spline->knots;
        const auto next = std::upper_bound(knots.begin(), knots.end(), root.parameter);
        if (next == knots.begin() || next == knots.end() ||
            adjusted_spans.contains(*std::prev(next)) || *std::prev(next) == root.parameter)
        {
          continue;
        }
        if (++root_proofs > max_root_proofs) {
          return {};
        }
        std::array patches{joint_patch(incident[0], root.parameter, curves),
                           joint_patch(incident[1], root.parameter, curves)};
        auto junction = bound_surface_junction(patches, constraint);
        if (!junction) {
          continue;
        }
        for (size_t side = 0; side < patches.size(); ++side) {
          patches[side].domain = junction->enclosure[side];
        }
        if (const auto refined = bound_surface_junction(patches, constraint)) {
          junction = refined;
        }
        auto point = plane_constraint ?
                         exact_plane_point(junction->position, constraint, allowance, [] {}) :
                         std::optional<Vec3>(junction->position);
        if (point && planar_seam) {
          point = exact_plane_point(*point, *flat->face->support, allowance, [] {});
          if (point) {
            Curve sample;
            sample.origin = *point;
            if (exact::line_plane_sign(constraint, sample, 0) != 0) {
              point.reset();
            }
          }
        }
        if (!point || junction->radius + length(*point - junction->position) > allowance) {
          continue;
        }
        const Vec3 old = evaluate(original, root.parameter);
        const double drift = length(old - *point);
        const double roundoff = 128 * std::numeric_limits<double>::epsilon() *
                                std::max({1.0, length(old), length(*point)});
        if (!(drift > roundoff && drift + junction->radius <= allowance) ||
            std::none_of(cutter_faces.begin(), cutter_faces.end(), [&](const FaceUse *cutter) {
              return classify_face_trim_point(source, *cutter->face, *point, {tolerance}) ==
                     PointClassification::Inside;
            }))
        {
          continue;
        }
        if (const auto updated = split_seam_span(refit, edge, root.parameter, *point, allowance)) {
          auto updated_maps = maps;
          bool maps_updated = true;
          for (size_t side = 0; side < incident.size(); ++side) {
            if (!two_spline_maps && !(planar_seam && side == curved_side)) {
              continue;
            }
            const SurfaceDomain &box = junction->enclosure[side];
            const Vec3 uv{
                std::midpoint(box.min[0], box.max[0]), std::midpoint(box.min[1], box.max[1]), 0};
            // The cylindrical angle is in radians. The local junction box
            // bounds the edit in UV, and the final map check bounds its
            // world-space error along the complete edge.
            const std::optional<double> chart_limit =
                plane_constraint && incident[side].face->support->kind != SurfaceKind::Cylinder ?
                    std::optional(allowance) : std::nullopt;
            const auto map = split_seam_span(maps[side], edge, root.parameter, uv, chart_limit);
            if (!map) {
              maps_updated = false;
              break;
            }
            updated_maps[side] = *map;
          }
          if (!maps_updated) {
            continue;
          }
          maps = std::move(updated_maps);
          refit = *updated;
          hits.adjusted.push_back(i);
          adjusted_spans.insert(*std::prev(next));
        }
      }
      crossings.push_back(std::move(hits));
    }
    if (!complete || adjusted_spans.empty() ||
        !std::all_of(crossings.begin(), crossings.end(), [&](const ConstraintCrossings &hits) {
          if (coefficient_updates == max_coefficient_updates) {
            return false;
          }
          const auto updated = intersect(refit, edge, *hits.support, refit_maps);
          return updated && same_crossings(*updated, hits);
        }))
    {
      continue;
    }
    if (planar_seam) {
      const auto map = planar_parameter_curve(
          refit, edge, *flat->face->support, flat->coedge->parameter_tolerance);
      if (!map) {
        continue;
      }
      maps[1 - curved_side] = *map;
    }
    // Recheck both face maps over the complete seam before changing the copy.
    bool mapped = true;
    for (size_t side = 0; side < incident.size() && mapped; ++side) {
      const SeamUse &use = incident[side];
      const auto patch = joint_patch(use, edge.start, curves);
      const auto check = check_parameter_curve(refit,
                                               maps[side],
                                               patch.support,
                                               edge,
                                               use.coedge->parameter_tolerance,
                                               patch.profile,
                                               patch.other_profile);
      mapped = check.status == ParameterCurveStatus::Verified;
    }
    if (!mapped) {
      continue;
    }
    if (!working) {
      working = source;
      working->affine_source.reset();
    }
    if (refit_maps) {
      for (size_t side = 0; side < incident.size(); ++side) {
        Face &copy = working->faces[incident[side].face->face - source.faces.data()];
        const auto replace_map = [&](std::vector<Coedge> &loop) {
          for (Coedge &use : loop) {
            if (use.edge == edge.id) {
              use.parameter_curve = std::make_shared<const Curve>(maps[side]);
            }
          }
        };
        replace_map(copy.outer);
        for (auto &hole : copy.holes) {
          replace_map(hole);
        }
      }
    }
    if (references.at(original.id) == 1) {
      working->curves[&original - source.curves.data()] = std::move(refit);
    }
    else {
      // Earlier Booleans can leave several trimmed fragments on one carrier.
      // Allocate a new carrier for the refitted interval in this private copy.
      if (working->next_id == std::numeric_limits<Id>::max()) {
        return {};
      }
      refit.id = working->next_id++;
      working->edges[&edge - source.edges.data()].curve = refit.id;
      working->curves.push_back(std::move(refit));
    }
  }
  if (working && validate_source(*working)) {
    return working;
  }
  return {};
}
}  // namespace blender::solid::detail
