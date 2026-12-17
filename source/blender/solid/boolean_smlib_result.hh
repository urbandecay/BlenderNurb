/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

struct UnmatchedSplineSupport : std::runtime_error {
  using std::runtime_error::runtime_error;
};

constexpr double smlib_transfer_tolerance = 1e-9;
/* Limit the movement of imported spline endpoints before checking the complete
 * spatial/UV correspondence at smlib_transfer_tolerance. */
constexpr double smlib_endpoint_repair_limit = 4 * smlib_transfer_tolerance;

template<typename Point> Vec3 blender_point(const Point &p)
{
  return {p.x, p.y, p.z};
}

RationalBSplineCurve read_spline(const SmBSplineCurve &source, bool uv)
{
  const gw_CURVE *raw = source.GetGwNurbPointer();
  if (!raw)
    throw std::runtime_error("Missing raw spline");
  RationalBSplineCurve curve;
  curve.degree = raw->p;
  curve.knots.assign(raw->knt->U, raw->knt->U + raw->knt->m + 1);
  for (unsigned i = 0; i < source.GetNumberControlPoints(); ++i) {
    const gw_CPOINT &p = raw->pol->Pw[i];
    const double w = p.w == NL_NOW ? 1.0 : p.w;
    curve.poles.push_back({p.x / w, p.y / w, uv ? 0.0 : p.z / w});
    curve.weights.push_back(w);
  }
  return curve;
}

Curve checked_spline(RationalBSplineCurve spline)
{
  auto curve = bspline_curve(std::move(spline));
  if (!curve)
    throw std::runtime_error("Invalid output B-spline");
  return std::move(*curve);
}

RationalBSplineCurve trim_spline(const SmBSplineCurve &source, double lo, double hi, bool uv)
{
  const auto *context = SmApiGetOrCreateContext();
  auto clipped = std::unique_ptr<SmBSplineCurve>(new (*context) SmBSplineCurve(source));
  SmExtent1d span;
  span.SetMinMax(lo, hi);
  check(clipped->Trim(span), "Trim result spline");
  RationalBSplineCurve result = read_spline(*clipped, uv);
  if (result.knots.front() != lo || result.knots.back() != hi) {
    const double eps = 32 * std::numeric_limits<double>::epsilon() *
                       std::max({1.0, std::abs(lo), std::abs(hi)});
    // Trim can snap a UV endpoint to a nearby existing knot. For a single
    // linear span, changing its two end knots is an affine reparameterization
    // with the same image. Bound the parameter shift relative to the span.
    // Imported trims still undergo the full spatial correspondence check.
    const bool linear_uv = uv && result.degree == 1 && result.poles.size() == 2 &&
                           result.weights.front() == result.weights.back() && hi > lo;
    const double limit = linear_uv ?
                             std::max(eps, 1024 * std::numeric_limits<double>::epsilon() * (hi - lo)) :
                             eps;
    if (std::abs(lo - result.knots.front()) > limit ||
        std::abs(hi - result.knots.back()) > limit)
    {
      throw std::runtime_error("Trim changed the edge parameter interval");
    }
    std::fill_n(result.knots.begin(), result.degree + 1, lo);
    std::fill_n(result.knots.end() - result.degree - 1, result.degree + 1, hi);
  }
  ensure_clamped(result.knots, result.degree + 1, result.poles.size());
  return result;
}

RationalBSplineCurve trim_authored(const Curve &source, double lo, double hi)
{
  if (source.kind == CurveKind::Line) {
    return {1, {lo, lo, hi, hi}, {evaluate(source, lo), evaluate(source, hi)}, {1.0, 1.0}};
  }
  if (source.kind != CurveKind::BSpline || !source.spline) {
    throw std::runtime_error("Unsupported authored parameter curve");
  }
  const auto &native = *source.spline;
  auto *raw = sm_AllocateNurbCurve(
      native.poles.size() - 1, native.degree, native.knots.size() - 1);
  if (!raw)
    throw std::bad_alloc();
  gw_CPOINT *p;
  gw_REAL *k;
  N_CrvGetCPtsAndKnots(raw, &p, &k);
  for (size_t i = 0; i < native.poles.size(); ++i) {
    const double w = native.weights[i];
    const Vec3 location = native.poles[i];
    N_CPtFromWxWyWz(w * location.x, w * location.y, NL_NOZ, w, &p[i]);
  }
  std::copy(native.knots.begin(), native.knots.end(), k);
  auto sm_curve = std::unique_ptr<SmBSplineCurve>(new (*SmApiGetOrCreateContext())
                                                      SmBSplineCurve(2));
  const auto status = sm_curve->SetFromGwNurb(0, raw);
  smos_Free(raw);
  check(status, "Read authored trim");
  return trim_spline(*sm_curve, lo, hi, true);
}

Curve read_edge_curve(const SmCurve &shape, double lo, double hi, Vec3 start, Vec3 end)
{
  if (const auto *line = dynamic_cast<const SmLine *>(&shape)) {
    SmPoint3d origin;
    SmVector3d direction;
    check(line->GetCanonical(origin, direction), "Read line");
    Curve primitive{0, CurveKind::Line, blender_point(origin), blender_point(direction)};
    const double gap = std::max(length(evaluate(primitive, lo) - start),
                                length(evaluate(primitive, hi) - end));
    const double roundoff = 8 * std::numeric_limits<double>::epsilon() *
                            std::max({1., length(start), length(end)});
    if (!(gap <= roundoff)) {
      // Edge intervals use NURBS parameters. A trimmed or reversed SmLine can
      // have a different canonical STEP domain. Evaluate in the edge domain
      // before judging the endpoint fit. Both parameterizations are affine.
      SmPoint3d first, last;
      check(line->EvaluatePoint(lo, first), "Read line start");
      check(line->EvaluatePoint(hi, last), "Read line end");
      if (!(lo < hi && length(blender_point(first) - start) <= smlib_transfer_tolerance &&
            length(blender_point(last) - end) <= smlib_transfer_tolerance))
      {
        throw std::runtime_error("Line misses its vertices");
      }
      // A corrected straight segment has an explicitly bounded UV trim. An
      // infinite analytic line would impose exact coplanarity on the support.
      return checked_spline({1, {lo, lo, hi, hi}, {start, end}, {1., 1.}});
    }
    return primitive;
  }
  const auto *spline = dynamic_cast<const SmBSplineCurve *>(&shape);
  if (!spline)
    throw std::runtime_error("Unsupported output edge");
  auto data = trim_spline(*spline, lo, hi, false);
  if (std::max(length(data.poles.front() - start), length(data.poles.back() - end)) >
      smlib_endpoint_repair_limit)
  {
    throw std::runtime_error("Spline misses its vertices");
  }
  data.poles.front() = start;
  data.poles.back() = end;
  return checked_spline(std::move(data));
}

bool matches_spline_support(const SmBSplineSurface &spline, const RationalBSplineSurface &native)
{
  auto *raw = spline.GetGwNurbPointer();
  if (!raw || !raw->knu || !raw->knv || raw->p != native.u_degree || raw->q != native.v_degree ||
      size_t(raw->knu->m + 1) != native.u_knots.size() ||
      size_t(raw->knv->m + 1) != native.v_knots.size() ||
      !std::equal(native.u_knots.begin(), native.u_knots.end(), raw->knu->U) ||
      !std::equal(native.v_knots.begin(), native.v_knots.end(), raw->knv->U))
  {
    return false;
  }
  gw_CPOINT **points;
  gw_REAL *u, *v;
  N_SrfGetCPtsAndKnots(raw, &points, &u, &v);
  // Retain the authored control net. With the same positive basis functions,
  // bound the displacement caused by rounding the poles and weights separately.
  double weight_drift = 0.0, pole_drift = 0.0, radius = 0.0;
  const Vec3 anchor = native.poles.front();
  for (size_t j = 0; j < native.v_count; ++j) {
    for (size_t i = 0; i < native.u_count; ++i) {
      const gw_CPOINT &p = points[i][j];
      const size_t index = j * native.u_count + i;
      const double w = p.w == NL_NOW ? 1.0 : p.w;
      const Vec3 pole = blender_point(p) / w;
      const double shift = length(pole - native.poles[index]);
      const double relative_weight = std::abs(w / native.weights[index] - 1.0);
      if (!(w > 0.0) || !std::isfinite(shift) || !std::isfinite(relative_weight)) {
        throw std::runtime_error("Invalid surviving spline control");
      }
      pole_drift = std::max(pole_drift, shift);
      weight_drift = std::max(weight_drift, relative_weight);
      radius = std::max(radius, length(native.poles[index] - anchor));
    }
  }
  // Positive weights normalize the basis. Each normalized coefficient changes
  // by at most twice the relative weight error divided by the minimum ratio.
  if (weight_drift >= 1.0 ||
      !(pole_drift + radius * (2.0 * weight_drift / (1.0 - weight_drift)) <=
        smlib_transfer_tolerance / 64))
  {
    return false;
  }
  return true;
}

Surface read_face_surface(const SmSurface &shape, const Surface &original)
{
  if (const auto *plane = dynamic_cast<const SmPlane *>(&shape)) {
    if (original.kind != SurfaceKind::Plane) {
      throw std::runtime_error("SMLib changed the authored surface kind");
    }
    SmAxis2Placement placement;
    check(plane->GetCanonical(placement), "Read plane");
    const auto scale = plane->GetUVScale();
    Surface surface;
    surface.origin = blender_point(placement.GetOrigin());
    surface.u = blender_point(placement.GetXAxis()) * scale.x;
    surface.v = blender_point(placement.GetYAxis()) * scale.y;
    return surface;
  }
  const auto *spline = dynamic_cast<const SmBSplineSurface *>(&shape);
  if (spline && (original.kind == SurfaceKind::Sphere || original.kind == SurfaceKind::Ruled)) {
    // SMLib returns its exact rational form for these supports. Its UV trims
    // use this chart and are checked together with the original 3D boundary.
    auto *raw = spline->GetGwNurbPointer();
    if (!raw || !raw->knu || !raw->knv) {
      throw std::runtime_error("Missing rational output support");
    }
    RationalBSplineSurface result;
    result.u_degree = raw->p;
    result.v_degree = raw->q;
    result.u_knots.assign(raw->knu->U, raw->knu->U + raw->knu->m + 1);
    result.v_knots.assign(raw->knv->U, raw->knv->U + raw->knv->m + 1);
    if (result.u_knots.size() <= size_t(result.u_degree + 1) ||
        result.v_knots.size() <= size_t(result.v_degree + 1)) {
      throw std::runtime_error("Invalid rational output knots");
    }
    result.u_count = result.u_knots.size() - result.u_degree - 1;
    result.v_count = result.v_knots.size() - result.v_degree - 1;
    gw_CPOINT **points;
    gw_REAL *u, *v;
    N_SrfGetCPtsAndKnots(raw, &points, &u, &v);
    for (size_t j = 0; j < result.v_count; ++j) {
      for (size_t i = 0; i < result.u_count; ++i) {
        const gw_CPOINT &point = points[i][j];
        const double weight = point.w == NL_NOW ? 1.0 : point.w;
        result.weights.push_back(weight);
        result.poles.push_back(blender_point(point) / weight);
      }
    }
    const auto converted = bspline_surface(result);
    if (!converted) {
      throw std::runtime_error("Invalid rational output support");
    }
    return *converted;
  }
  if (!spline || original.kind != SurfaceKind::BSpline)
    throw std::runtime_error("Unsupported output surface");
  if (!matches_spline_support(*spline, *original.spline)) {
    throw std::runtime_error("Surviving support differs from authored geometry");
  }
  return original;
}

Curve project_plane_trim(const Curve &spatial, const Surface &plane)
{
  const auto flatten = [&](Vec3 offset) -> Vec3 {
    return {dot(offset, plane.u) / dot(plane.u, plane.u),
            dot(offset, plane.v) / dot(plane.v, plane.v),
            0.};
  };
  if (spatial.kind == CurveKind::Line) {
    return {0, CurveKind::Line, flatten(spatial.origin - plane.origin), flatten(spatial.u)};
  }
  RationalBSplineCurve result = *spatial.spline;
  for (Vec3 &p : result.poles) {
    p = flatten(p - plane.origin);
  }
  return checked_spline(std::move(result));
}

const Coedge *authored_trim(const Face &source, Id edge_id)
{
  const auto scan = [&](const std::vector<Coedge> &uses) {
    return std::ranges::find_if(uses, [&](const Coedge &use) { return use.edge == edge_id; });
  };
  const auto outer = scan(source.outer);
  if (outer != source.outer.end())
    return &*outer;
  for (const auto &hole : source.holes) {
    const auto rim = scan(hole);
    if (rim != hole.end())
      return &*rim;
  }
  return nullptr;
}

std::optional<RationalBSplineCurve> recover_authored_trim(const Coedge &inherited,
                                                          const ModelIndex &indices,
                                                          const Edge &rim,
                                                          const Curve &result)
{
  if (!inherited.parameter_curve)
    return {};
  const auto &edge = *indices.edges.at(inherited.edge);
  const auto &curve = *indices.curves.at(edge.curve);
  double lo = rim.start, hi = rim.end;
  if (curve.kind == CurveKind::Line) {
    const auto parameter = [&](double t) {
      return dot(evaluate(result, t) - curve.origin, curve.u) / dot(curve.u, curve.u);
    };
    lo = parameter(rim.start);
    hi = parameter(rim.end);
  }
  const auto choices = std::minmax(edge.start, edge.end);
  const double eps = 16 * std::numeric_limits<double>::epsilon() *
                     std::max({1., std::abs(lo), std::abs(hi)});
  if (std::min(lo, hi) < choices.first - eps || std::max(lo, hi) > choices.second + eps) {
    return {};
  }
  lo = std::clamp(lo, choices.first, choices.second);
  hi = std::clamp(hi, choices.first, choices.second);
  if (hi == lo)
    return {};
  // This is a candidate filter. Native validation checks the entire interval after
  // joining the UV boundary, regardless of the source identity reported by SMLib.
  for (double fraction : {0.0, 0.5, 1.0}) {
    if (length(evaluate(curve, std::lerp(lo, hi, fraction)) -
               evaluate(result, std::lerp(rim.start, rim.end, fraction))) >
        smlib_transfer_tolerance)
    {
      return {};
    }
  }
  auto result_trim = trim_authored(*inherited.parameter_curve, std::min(lo, hi), std::max(lo, hi));
  if (lo > hi) {
    std::reverse(result_trim.knots.begin(), result_trim.knots.end());
    std::reverse(result_trim.poles.begin(), result_trim.poles.end());
    std::reverse(result_trim.weights.begin(), result_trim.weights.end());
  }
  // Preserve an unchanged chart exactly. A redundant normalize/denormalize
  // can split one knot into neighboring doubles on the 3D and UV curves.
  if (lo != rim.start || hi != rim.end) {
    for (double &knot : result_trim.knots) {
      knot = std::lerp(rim.start, rim.end, (knot - lo) / (hi - lo));
    }
  }
  return result_trim;
}

const Curve *unchanged_edge(const ModelIndex &indices,
                            Id source_id,
                            const SmCurve &shape,
                            double low,
                            double high,
                            Vec3 start,
                            Vec3 end)
{
  const Edge *rim = indices.edges.contains(source_id) ? indices.edges.at(source_id) : nullptr;
  const auto *vendor_spline = dynamic_cast<const SmBSplineCurve *>(&shape);
  if (!rim || !vendor_spline || dynamic_cast<const SmLine *>(&shape) ||
      low < std::min(rim->start, rim->end) || high > std::max(rim->start, rim->end))
  {
    return nullptr;
  }
  const Curve *authored = indices.curves.at(rim->curve);
  if (!authored || authored->kind != CurveKind::BSpline)
    return nullptr;

  // Compare the imported homogeneous coefficients before they are projected
  // back to Cartesian form. Changed or refitted edges take the conversion path.
  const RationalBSplineCurve &spline = *authored->spline;
  const gw_CURVE *raw = vendor_spline->GetGwNurbPointer();
  if (!raw || raw->p != spline.degree || size_t(raw->knt->m + 1) != spline.knots.size() ||
      vendor_spline->GetNumberControlPoints() != spline.poles.size() ||
      !std::equal(spline.knots.begin(), spline.knots.end(), raw->knt->U))
  {
    return nullptr;
  }
  for (size_t i = 0; i < spline.poles.size(); ++i) {
    const gw_CPOINT &pole = raw->pol->Pw[i];
    const double w = pole.w == NL_NOW ? 1.0 : pole.w;
    const Vec3 weighted = spline.poles[i] * spline.weights[i];
    if (w != spline.weights[i] || blender_point(pole) != weighted)
      return nullptr;
  }

  const double roundoff = 8 * std::numeric_limits<double>::epsilon() *
                          std::max({1., length(start), length(end)});
  if (length(evaluate(*authored, low) - start) > roundoff ||
      length(evaluate(*authored, high) - end) > roundoff)
  {
    return nullptr;
  }
  return authored;
}

Model convert_result(const SmBrepData &data,
                     const Model &original,
                     const ModelIndex &indices,
                     const std::unordered_set<Id> &operand_faces,
                     std::vector<BooleanFaceSource> &origins,
                     Id first_id = 0)
{
  if (!first_id) {
    first_id = original.next_id;
  }
  const size_t new_ids = size_t(data.m_vVertices.GetSize()) + 2 * size_t(data.m_vEdges.GetSize()) +
                         2 * size_t(data.m_vFaces.GetSize());
  if (new_ids >= std::numeric_limits<Id>::max() - first_id) {
    throw std::runtime_error("SMLib result exhausted native identities");
  }
  Model model;
  model.next_id = first_id;
  model.vertices.reserve(data.m_vVertices.GetSize());
  model.curves.reserve(data.m_vEdges.GetSize());
  model.edges.reserve(data.m_vEdges.GetSize());
  model.surfaces.reserve(data.m_vFaces.GetSize());
  model.faces.reserve(data.m_vFaces.GetSize());
  origins.reserve(data.m_vFaces.GetSize());
  for (ULONG i = 0; i < data.m_vVertices.GetSize(); ++i) {
    model.vertices.push_back({model.next_id++, blender_point(data.m_vVertices[i].m_vPoint)});
  }
  std::vector<bool> original_spatial;
  for (ULONG i = 0; i < data.m_vEdges.GetSize(); ++i) {
    const auto &native = data.m_vEdges[i];
    const auto &a = model.vertices.at(native.m_lStartVertex);
    const auto &b = model.vertices.at(native.m_lEndVertex);
    const double lo = native.m_vInterval.GetMin(), hi = native.m_vInterval.GetMax();
    const auto &record = *data.m_v3DCurves[native.m_lCurve];
    const Curve *previous = unchanged_edge(
        indices, native.m_lUserIndex1, record, lo, hi, a.position, b.position);
    original_spatial.push_back(previous != nullptr);
    Curve shape = previous ? *previous : read_edge_curve(record, lo, hi, a.position, b.position);
    shape.id = model.next_id++;
    model.edges.push_back({model.next_id++, shape.id, {a.id, b.id}, lo, hi});
    model.curves.push_back(std::move(shape));
  }
  std::vector<int> orientations(data.m_vFaces.GetSize(), 0);
  for (ULONG i = 0; i < data.m_vRegions[0].m_lNumShells; ++i) {
    const auto &shell = data.m_vShells[data.m_vRegions[0].m_lStartShell + i];
    for (ULONG use = shell.m_lFaceuseStart; use < shell.m_lFaceuseStart + shell.m_lNumFaceuses;
         ++use)
    {
      const auto &value = data.m_vFaceuses[use];
      auto &orientation = orientations.at(value.m_lFace);
      if (orientation)
        throw std::runtime_error("Duplicate outer face use");
      orientation = value.m_bOrientation == TRUE ? 1 : -1;
    }
  }

  std::map<Id, Id> groups;
  std::vector<Id> spline_supports;
  for (ULONG i = 0; i < data.m_vFaces.GetSize(); ++i) {
    const auto &record = data.m_vFaces[i];
    if (!operand_faces.contains(record.m_lUserIndex1) || !orientations[i]) {
      throw std::runtime_error("Missing face ancestry or orientation");
    }
    const Face *source = indices.faces.at(record.m_lUserIndex1);
    const Surface &authored = *indices.surfaces.at(source->surface);
    const SmSurface &shape = *data.m_vSurfaces[record.m_lSurface];
    const auto *spline = dynamic_cast<const SmBSplineSurface *>(&shape);
    Surface support;
    // Coincident faces of translated copies can retain one face's ancestry
    // but use the other operand's UV chart. Require a full control-net and
    // knot match against an input support before accepting a different chart.
    const bool switched_chart = spline && authored.kind == SurfaceKind::BSpline &&
                                !matches_spline_support(*spline, *authored.spline);
    if (switched_chart) {
      if (spline_supports.empty()) {
        for (const Id id : operand_faces) {
          const Surface &candidate = *indices.surfaces.at(indices.faces.at(id)->surface);
          if (candidate.kind == SurfaceKind::BSpline) {
            spline_supports.push_back(candidate.id);
          }
        }
        std::ranges::sort(spline_supports);
      }
      const auto found = std::ranges::find_if(spline_supports, [&](Id id) {
        return matches_spline_support(*spline, *indices.surfaces.at(id)->spline);
      });
      if (found == spline_supports.end()) {
        throw UnmatchedSplineSupport("Surviving support differs from all operand charts");
      }
      support = *indices.surfaces.at(*found);
    }
    else {
      support = read_face_surface(shape, authored);
    }
    support.id = model.next_id++;
    Face result;
    result.id = model.next_id++;
    result.surface = support.id;
    result.orientation = orientations[i];
    origins.push_back({result.id, source->id});
    if (source->group) {
      result.group = groups.try_emplace(source->group, result.id).first->second;
    }
    if (!record.m_lNumLoops) {
      throw std::runtime_error("SMLib output face has no boundary");
    }
    for (ULONG l = 0; l < record.m_lNumLoops; ++l) {
      const auto &loop = data.m_vLoops[record.m_lStartLoop + l];
      std::vector<Coedge> &boundary = l ? result.holes.emplace_back() : result.outer;
      std::vector<RationalBSplineCurve> curved_trims;
      std::vector<const Coedge *> exact_trims;
      if (loop.m_lLoopType != 0 || !loop.m_lNumEU)
        throw std::runtime_error("Unsupported bound");
      for (ULONG j = 0; j < loop.m_lNumEU; ++j) {
        const auto &use = data.m_vEdgeuses[loop.m_lStartEU + j];
        const Edge &edge = model.edges.at(use.m_lEdge);
        const Curve &spatial = model.curves.at(use.m_lEdge);
        boundary.push_back({edge.id, use.m_bOrientation == FALSE, {}, smlib_transfer_tolerance});
        if (support.kind == SurfaceKind::Plane) {
          boundary.back().parameter_curve = std::make_shared<const Curve>(
              project_plane_trim(spatial, support));
          continue;
        }
        const auto &native = data.m_vEdges[use.m_lEdge];
        exact_trims.push_back(nullptr);
        // An inherited UV curve is valid only on its original chart.
        const Coedge *inherited = switched_chart ? nullptr :
                                                  authored_trim(*source, native.m_lUserIndex1);
        if (inherited) {
          auto source_trim = recover_authored_trim(*inherited, indices, edge, spatial);
          if (source_trim) {
            curved_trims.push_back(std::move(*source_trim));
            if (original_spatial[use.m_lEdge]) {
              // Keep the same positions at junctions when the original trim can be used.
              auto &poles = curved_trims.back().poles;
              poles.front() = evaluate(*inherited->parameter_curve, edge.start);
              poles.back() = evaluate(*inherited->parameter_curve, edge.end);
              exact_trims.back() = inherited;
            }
            continue;
          }
        }
        if (use.m_lUVCurve >= data.m_vUVCurves.GetSize())
          throw std::runtime_error("Missing spline trim");
        const auto *trim = dynamic_cast<const SmBSplineCurve *>(data.m_vUVCurves[use.m_lUVCurve]);
        if (!trim)
          throw std::runtime_error("Unsupported UV curve");
        curved_trims.push_back(trim_spline(*trim, edge.start, edge.end, true));
      }
      if (support.kind == SurfaceKind::BSpline) {
        for (size_t j = 0; j < boundary.size(); ++j) {
          const size_t prev = j == 0 ? boundary.size() - 1 : j - 1;
          const auto &before = curved_trims[prev].poles;
          auto &after = curved_trims[j].poles;
          const Vec3 last = boundary[prev].reversed ? before.front() : before.back();
          Vec3 &first = boundary[j].reversed ? after.back() : after.front();
          if (length(last - first) > smlib_endpoint_repair_limit) {
            throw std::runtime_error("Spline UV join gap");
          }
          if (exact_trims[j] && !exact_trims[prev]) {
            auto &prior = curved_trims[prev].poles;
            (boundary[prev].reversed ? prior.front() : prior.back()) = first;
          }
          else {
            if (first != last)
              exact_trims[j] = nullptr;
            first = last;
          }
        }
        for (size_t j = 0; j < boundary.size(); ++j) {
          if (const Coedge *old = exact_trims[j]) {
            boundary[j].parameter_curve = old->parameter_curve;
            boundary[j].parameter_tolerance = std::min(old->parameter_tolerance,
                                                       smlib_transfer_tolerance);
          }
          else {
            boundary[j].parameter_curve = std::make_shared<const Curve>(
                checked_spline(std::move(curved_trims[j])));
          }
        }
      }
    }
    model.surfaces.push_back(std::move(support));
    model.faces.push_back(std::move(result));
  }
  return model;
}
