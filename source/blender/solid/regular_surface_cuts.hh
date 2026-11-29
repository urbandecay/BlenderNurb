/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include <set>

#include "SOL_face_regions.hh"
#include "SOL_surface_search.hh"
#include "SOL_uv_arrangement.hh"

namespace blender::solid::detail {

struct SplinePlanePairCache;

/** A certified cut endpoint on an original boundary. The other incident
 * face must report the same isolated root before graph publication. */
struct RegularRimRoot {
  Id event, edge, face, opposite_support;
  double parameter;
};

struct RegularSurfaceCuts {
  std::vector<IntersectionEvent> events;
  std::vector<IntersectionCurve> cuts;
  std::vector<RegularRimRoot> rims;
  size_t segments = 0;
  size_t spline_visits = 0, spline_coefficient_updates = 0, junction_visits = 0, conic_visits = 0;
};

/** Lift a straight, fixed-coordinate rim of an authored spline chart. */
std::optional<Curve> exact_affine_spline_rim_lift(const Surface &support, const Curve &map);

/** Expand the outer knot spans for root discovery. The original finite trim
 * still determines which of those roots belong to the face. */
bool pad_spline_boundary_for_roots(SurfacePatch &patch);

/** Lift a projected spline curve along the omitted coordinate for planar root isolation. */
Surface lift_projected_spline_rim(const Curve &curve);

/** Recover the four fixed coordinates of an authored rectangular native trim. */
std::optional<SurfaceDomain> rectangular_native_trim_domain(const Model &source, const Face &face);

/** Recover a constant axial level only when the native rim and its map agree exactly. */
std::optional<double> exact_cylinder_rim_height(const Curve &rim,
                                                const Curve &map,
                                                const Surface &cylinder);

/** A rectangular native cylinder trim with two exact original height rims. */
std::optional<SurfaceDomain> exact_cylinder_height_domain(const Model &source, const Face &face);

/** Prove that an isolated transverse conic root is outside an exact axial trim. */
bool conic_root_outside_cylinder_height(const Curve &conic,
                                       const Surface &cylinder,
                                       const SurfaceDomain &domain,
                                       std::array<double, 2> bracket,
                                       size_t &work);

/** Find original conic rims covering every part of an oblique plane/cylinder
 * section that can reach both validated face trims. No geometry is added. */
std::optional<std::vector<Id>> cylinder_planar_rims_cover_section(
    const Model &source,
    Id planar_face,
    Id cylinder_face,
    IntersectionTolerance tolerance,
    size_t &work);

/** Return the new arcs of a mixed section. The reported original rims must be
 * clipped by their planar neighbors separately before publishing any cuts. */
PlanarQuadricSection section_planar_cylinder_with_saved_rims(
    const Model &source,
    Id plane_face,
    Id cylinder_face,
    BoundaryPlaneOptions options,
    size_t max_segments,
    std::set<Id> &rims);

inline bool regular_quadric_kind(SurfaceKind kind)
{
  return kind == SurfaceKind::Cylinder || kind == SurfaceKind::Sphere;
}

inline bool mixed_spline_contour_pair(SurfaceKind first, SurfaceKind second)
{
  if (second == SurfaceKind::BSpline) {
    std::swap(first, second);
  }
  return first == SurfaceKind::BSpline &&
         (regular_quadric_kind(second) || second == SurfaceKind::Cone);
}

inline bool conical_generator_pair(SurfaceKind first, SurfaceKind second)
{
  if (second == SurfaceKind::Cone) {
    std::swap(first, second);
  }
  return first == SurfaceKind::Cone &&
         (second == SurfaceKind::Cylinder || second == SurfaceKind::Cone);
}

inline bool cone_sphere_pair(SurfaceKind first, SurfaceKind second)
{
  return (first == SurfaceKind::Cone && second == SurfaceKind::Sphere) ||
         (second == SurfaceKind::Cone && first == SurfaceKind::Sphere);
}

/** Regular branches between transverse native rim crossings, or proved
 * separation. The curve fitter is support-independent. This caller requires
 * rectangular charts and original edge correspondence for endpoints. */
std::optional<RegularSurfaceCuts> collect_regular_surface_cuts(const Model &source,
                                                               const std::array<Id, 2> &faces,
                                                               PlanarQuadricGraphOptions options,
                                                               size_t &chart_work,
                                                               size_t &fitting_work,
                                                               size_t &conic_work);

/** Certify complete regular contours on rectangular trims. In a spline pair,
 * the supplied chart limits must cover both trims. A contour can end on a
 * clamped spline rim with an independently verified planar neighbor cut. */
std::optional<RegularSurfaceCuts> collect_surface_contours(
    const Model &source,
    const std::array<Id, 2> &faces,
    PlanarQuadricGraphOptions options,
    size_t &chart_work,
    size_t &fitting_work,
    const std::array<SurfaceDomain, 2> *chart_limits = nullptr);

struct RegularTrimContact {
  IntersectionEvent event;
  std::array<SurfaceUV, 2> maps;
  std::array<SurfaceDomain, 2> enclosure;
  /** The chart with an exact contact on the original straight trim. Bind its
   * witness to the fitted edge when the branch is published. */
  std::optional<int> exact_line_contact_side = std::nullopt;
  /** Fit endpoints from the lifted trim when its proved contact has slightly
   * different coordinates from the stored rim contact used for topology. */
  std::optional<std::array<SurfaceUV, 2>> fit_maps = std::nullopt;
  /** Owner chart of an exact double rim contact on a cylinder. The contour
   * follows the constant-height rim tangent on this chart. */
  std::optional<int> grazing_rim_side = std::nullopt;
  /** Both original trims meet here. The contour walker still verifies the
   * common material membership in each interval adjacent to the junction. */
  bool common_rim_contact = false;
  /** The crossing is an exact existing corner on its owning chart. */
  bool corner_contact = false;

  bool toggles_overlap() const
  {
    return !grazing_rim_side && !common_rim_contact;
  }
};

/** Trace, prove and fit the complete set of regular monotone branches of the
 * two supports. The caller supplies all crossings of the given trim classifiers.
 * A missing classifier means the caller separately verifies that face's trim.
 * Contacts retain their independently verified native edge attachments. */
std::optional<RegularSurfaceCuts> collect_trimmed_regular_branches(
    const Model &source,
    const std::array<Id, 2> &faces,
    PlanarQuadricGraphOptions options,
    std::span<const RegularTrimContact> contacts,
    const std::array<const UVTrimClassifier *, 2> &trims,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &trim_work,
    const std::array<int, 2> *plane_trim_axes = nullptr);

/** Prove an open section of a trimmed spline and a quadric chart using
 * crossings tied to their original borders. */
RegularSurfaceCuts collect_trimmed_spline_quadric_section(const Model &source,
                                                            const std::array<Id, 2> &faces,
                                                            PlanarQuadricGraphOptions options,
                                                            size_t &chart_work,
                                                            size_t &fitting_work);

/** Discover all trim crossings of two spline faces, borrowing each shared
 * attachment from its incident planar face before fitting the section. */
std::optional<RegularSurfaceCuts> collect_trimmed_spline_section(
    const Model &source,
    const std::array<Id, 2> &faces,
    PlanarQuadricGraphOptions options,
    const std::array<const UVTrimClassifier *, 2> &trims,
    size_t &chart_work,
    size_t &fitting_work,
    size_t &trim_work,
    const SplinePlanePairCache *plane_cache = nullptr);

bool monotone_fitted_uv(const Curve &map, const Edge &edge);
bool simple_fitted_uv(const Curve &map, const Edge &edge, size_t &work);
/** Clip a regular intersection of two quadric charts using verified
 * crossings on the original, possibly curved rims. */
RegularSurfaceCuts collect_trimmed_quadric_section(const Model &source,
                                                    const std::array<Id, 2> &faces,
                                                    PlanarQuadricGraphOptions options,
                                                    size_t &chart_work,
                                                    size_t &fitting_work,
                                                    size_t &conic_work);

/** Prove a straight border and a spline border can touch only at already
 * shared native endpoints, using the spline's exact control hull. */
bool affine_uv_border_separates(
    const Curve &a, const Edge &ea, const Curve &b, const Edge &eb, size_t &work);

bool fitted_uv_interiors_separate(
    const Curve &a, const Edge &ea, const Curve &b, const Edge &eb, size_t &work,
    bool compare_monotone_graphs = false);

}  // namespace blender::solid::detail
