/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "SOL_intersection_graph.hh"
#include "SOL_spline.hh"

#include <set>
#include <stdexcept>

namespace blender::solid::detail {
/** During bounded planar sectioning, retain the native mapped rim as a
 * coincident edge when an adjacent face supplies the exact cutter support. */
BoundaryPlaneIntersections intersect_planar_section_boundaries(
    const Model &source,
    Id face_id,
    const Surface &plane,
    BoundaryPlaneOptions options,
    std::set<Id> &mapped_rims,
    size_t &junction_visits);

/** Use the same regular spline/quadric root representative as the paired
 * spline face section. Endpoint and tangent cases retain the native fallback. */
BoundaryPlaneIntersections intersect_regular_quadric_boundaries(
    const Model &source, Id face, const Surface &quadric, BoundaryPlaneOptions options,
    bool allow_conic_tangencies = false);

/** Resolve transverse interior contacts between an original straight rim and
 * conic. Exact coplanar lines need no supporting faces. A rounded spatial line
 * requires the two original planar faces to establish its position. */
std::optional<std::vector<IntersectionEvent>> saved_planar_rim_conic_contacts(
    const Model &source,
    Id rim,
    Id conic,
    IntersectionTolerance tolerance,
    size_t &work);

struct PlanarSplineConicContact {
  IntersectionEvent event;
  std::array<double, 2> spline_bracket, conic_bracket;
};
/** Isolate all simple interior crossings of a spline and a finite elliptic
 * arc in the same original plane, with both native edge attachments. */
std::optional<std::vector<PlanarSplineConicContact>> planar_spline_conic_crossings(
    const Curve &spline,
    const Edge &spline_trim,
    const Curve &conic,
    const Edge &conic_trim,
    const Surface &plane,
    double tolerance,
    size_t &work);

/** Prove that two finite coplanar trims are disjoint or meet at one existing
 * endpoint. The supplied maps use the same planar chart. */
bool prove_planar_spline_trim_contact(const Model &source,
                                     const Surface &plane,
                                     const std::array<const Edge *, 2> &edges,
                                     const std::array<const Curve *, 2> &curves,
                                     const std::array<const Curve *, 2> &maps,
                                     double tolerance,
                                     double chart_clearance,
                                     size_t &work,
                                     std::optional<IntersectionEvent> &contact);

inline bool same_linear_spline(const RationalBSplineCurve &a, const RationalBSplineCurve &b)
{
  return a.degree == 1 && b.degree == 1 && a.poles.size() == 2 && b.poles.size() == 2 &&
         a.knots.size() == 4 && b.knots.size() == 4 && a.weights.size() == 2 &&
         b.weights.size() == 2 && a.knots == b.knots && a.poles == b.poles && a.weights == b.weights;
}

inline bool same_curve_geometry(const Curve &a, const Curve &b)
{
  // Separate face pairs can independently project the same linear spline.
  return a.kind == b.kind && a.origin == b.origin && a.u == b.u && a.v == b.v &&
         a.w == b.w &&
         (a.spline == b.spline || (a.spline && b.spline && same_linear_spline(*a.spline, *b.spline)));
}
/** Check the declared role against original topology, never positional proximity.
 * Repeated/seam occurrences require a separate chart resolution. */
inline void require_boundary_role(const Face &face, const IntersectionFaceArc &arc,
                                  size_t &visits, size_t max_visits = 1048576)
{
  size_t count = 0;
  const Coedge *original = nullptr;
  auto scan = [&](const auto &loop) {
    for (const auto &use : loop) {
      if (visits == max_visits)
        throw std::runtime_error("Native boundary incidence work limit exceeded");
      ++visits;
      if (use.edge == arc.use.edge) { ++count; original = &use; }
    }
  };
  scan(face.outer); for (const auto &hole : face.holes) scan(hole);
  if (arc.source_boundary ? (count != 1 || original->reversed != arc.use.reversed) : count != 0)
    throw std::runtime_error("Cut boundary role disagrees with original native face topology");
  if (arc.source_boundary && original->parameter_curve &&
      (!arc.use.parameter_curve || !same_curve_geometry(*original->parameter_curve,*arc.use.parameter_curve)))
    throw std::runtime_error("Reused interface changed its original boundary parameter chart");
}
}  // namespace blender::solid::detail
