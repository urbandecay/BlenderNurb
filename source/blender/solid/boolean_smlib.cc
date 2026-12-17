/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <SmApiBrep.h>
#include <SmApiGeneral.h>
#include <SmBSplineCurve.h>
#include <SmBSplineSurface.h>
#include <SmBrep.h>
#include <SmBrepData.h>
#include <SmEdge.h>
#include <SmFace.h>
#include <SmLine.h>
#include <SmMerge.h>
#include <SmNurbsSrf.h>
#include <SmPlane.h>
#include <SmSphere.h>
#include <SmVertex.h>
#include <nurbs.h>

#include "BLI_task.hh"

#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "boolean_smlib.hh"
#include "face_groups.hh"
#include "id_index.hh"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

using namespace blender::solid;
using Clock = std::chrono::steady_clock;

namespace {
/* The default SMLib context and its traversal marks are process-global. */
std::mutex smlib_context_mutex;

void check(SmStatus status, const char *operation)
{
  if (status != SM_SUCCESS) {
    throw std::runtime_error(std::string(operation) + " status " + std::to_string(int(status)));
  }
}

void ensure_clamped(const std::vector<double> &knots, unsigned order, unsigned count)
{
  if (order < 2 || count < order || order - 1 > NL_MAXDEG || knots.size() != count + order ||
      knots.front() != knots[order - 1] || knots[count] != knots.back())
  {
    throw std::runtime_error("Unclamped or unsupported spline");
  }
}

template<typename Point> Point smlib_point(Vec3 p)
{
  return Point(p.x, p.y, p.z);
}

ULONG vendor_id(Id id)
{
  if (id >= SM_UNDEF_ULONG)
    throw std::runtime_error("Input identity exceeds SMLib range");
  return ULONG(id);
}

auto make_spline_curve(const SmContext &context, const RationalBSplineCurve &source, bool uv)
{
  ensure_clamped(source.knots, source.degree + 1, source.poles.size());
  auto *raw = sm_AllocateNurbCurve(
      source.poles.size() - 1, source.degree, source.knots.size() - 1);
  if (!raw)
    throw std::bad_alloc();
  gw_CPOINT *p;
  gw_REAL *k;
  N_CrvGetCPtsAndKnots(raw, &p, &k);
  for (size_t i = 0; i < source.poles.size(); ++i) {
    const double w = source.weights[i];
    const Vec3 c = source.poles[i];
    N_CPtFromWxWyWz(c.x * w, c.y * w, uv ? NL_NOZ : c.z * w, w, &p[i]);
  }
  std::copy(source.knots.begin(), source.knots.end(), k);
  auto curve = std::unique_ptr<SmBSplineCurve>(new (context) SmBSplineCurve(uv ? 2 : 3));
  const SmStatus status = curve->SetFromGwNurb(0, raw);
  smos_Free(raw);
  check(status, "Read spline input");
  return curve;
}

SmBSplineSurface *make_spline_surface(const SmContext &context,
                                      const RationalBSplineSurface &source)
{
  const size_t nu = source.u_count, nv = source.v_count;
  ensure_clamped(source.u_knots, source.u_degree + 1, nu);
  ensure_clamped(source.v_knots, source.v_degree + 1, nv);
  auto *raw = sm_AllocateNurbSurface(nu - 1,
                                     nv - 1,
                                     source.u_degree,
                                     source.v_degree,
                                     source.u_knots.size() - 1,
                                     source.v_knots.size() - 1);
  if (!raw)
    throw std::bad_alloc();
  gw_CPOINT **p;
  gw_REAL *u, *v;
  N_SrfGetCPtsAndKnots(raw, &p, &u, &v);
  std::copy(source.u_knots.begin(), source.u_knots.end(), u);
  std::copy(source.v_knots.begin(), source.v_knots.end(), v);
  for (size_t i = 0; i < nu; ++i) {
    for (size_t j = 0; j < nv; ++j) {
      const size_t index = j * nu + i;
      const Vec3 c = source.poles[index];
      const double w = source.weights[index];
      N_CPtFromWxWyWz(c.x * w, c.y * w, c.z * w, w, &p[i][j]);
    }
  }
  return new (context) SmBSplineSurface(raw, FALSE, &context);
}

struct ModelIndex {
  const IdIndex<Vertex> vertices;
  const IdIndex<Edge> edges;
  const IdIndex<Curve> curves;
  const IdIndex<Surface> surfaces;
  const IdIndex<Face> faces;

  explicit ModelIndex(const Model &model)
      : vertices(model.vertices),
        edges(model.edges),
        curves(model.curves),
        surfaces(model.surfaces),
        faces(model.faces)
  {
  }
};

/** Only the rounded-solid bridge needs to represent these bounded analytic edges as splines. */
Curve rounded_solid_edge(const Curve &source, double low, double high)
{
  if (source.kind == CurveKind::RationalQuadratic) {
    const auto spline = bspline_curve({2,
                                      {0, 0, 0, 1, 1, 1},
                                      {source.origin, source.u, source.v},
                                      {source.w.x, source.w.y, source.w.z}});
    if (!spline) {
      throw std::runtime_error("Invalid rational rounding edge");
    }
    return *spline;
  }
  if (source.kind != CurveKind::Conic) {
    return source;
  }
  if (!(low < high && high - low <= std::numbers::pi / 2)) {
    throw std::runtime_error("Unsupported conic rounding span");
  }
  const double weight = std::cos((high - low) * 0.5);
  const Vec3 middle = evaluate(source, std::midpoint(low, high));
  const auto spline = bspline_curve({2,
                                    {low, low, low, high, high, high},
                                    {evaluate(source, low),
                                     source.origin + (middle - source.origin) / weight,
                                     evaluate(source, high)},
                                    {1, weight, 1}});
  if (!spline) {
    throw std::runtime_error("Invalid conic rounding edge");
  }
  return *spline;
}

#include "boolean_smlib_result.hh"

Surface orthonormal_plane(Surface plane)
{
  const Vec3 normal = cross(plane.u, plane.v);
  plane.u = plane.u / length(plane.u);
  plane.v = cross(normal / length(normal), plane.u);
  return plane;
}

struct LocalEdge {
  ULONG index;
  double scale;
  std::array<long, 2> uses{-1, -1};
};

struct PreparedUse {
  LocalEdge *local_edge;
  bool forward;
  std::unique_ptr<SmBSplineCurve> shape;
};

struct ChartBounds {
  Vec3 minimum{INFINITY, INFINITY, 0};
  Vec3 maximum{-INFINITY, -INFINITY, 0};
  bool bounded_spline_trim = true;

  void add(Vec3 p)
  {
    minimum.x = std::min(minimum.x, p.x);
    minimum.y = std::min(minimum.y, p.y);
    maximum.x = std::max(maximum.x, p.x);
    maximum.y = std::max(maximum.y, p.y);
  }

  void add_spline_trim(const RationalBSplineCurve &trim)
  {
    if (!bounded_spline_trim) {
      return;
    }
    for (size_t i = 0; i < trim.poles.size(); ++i) {
      const Vec3 pole = trim.poles[i];
      const double weight = trim.weights[i];
      const Vec3 homogeneous{pole.x * weight, pole.y * weight, 0};
      if (weight <= 0 || !std::isnormal(weight) || !std::isnormal(1 / weight) ||
          (pole.x != 0 && !std::isnormal(homogeneous.x)) ||
          (pole.y != 0 && !std::isnormal(homogeneous.y)))
      {
        bounded_spline_trim = false;
        return;
      }
      // Include both the authored pole and the coordinate represented by the
      // rounded homogeneous values passed to SMLib.
      const Vec3 packed{homogeneous.x / weight, homogeneous.y / weight, 0};
      if (!std::isfinite(packed.x) || !std::isfinite(packed.y)) {
        bounded_spline_trim = false;
        return;
      }
      add(pole);
      add(packed);
    }
  }

  void apply(SmExtent2d &bounds) const
  {
    check(bounds.SetMinMax(minimum.x, minimum.y, maximum.x, maximum.y), "Invalid face interval");
  }

  bool apply_spline(SmExtent2d &bounds,
                    const std::array<SplineDomain, 2> &domain,
                    const bool restrict_domain) const
  {
    std::array<SplineDomain, 2> search = domain;
    bool restricted = false;
    if (restrict_domain && bounded_spline_trim) {
      // Positive weights enclose each trimming curve in its UV control hull.
      // The trimmed region lies inside the bounds of its outer loop. Pad the
      // hull for conversion/evaluation roundoff and keep the support unchanged.
      for (int axis = 0; axis < 2; ++axis) {
        const SplineDomain limit = domain[axis];
        const double pad = 64 * std::numeric_limits<double>::epsilon() *
                           std::max({1., std::abs(limit.min), std::abs(limit.max)});
        const double low = std::max(limit.min, std::nextafter(minimum[axis] - pad, -INFINITY));
        const double high = std::min(limit.max, std::nextafter(maximum[axis] + pad, INFINITY));
        if (low < high) {
          search[axis] = {low, high};
          restricted |= low > limit.min || high < limit.max;
        }
      }
    }
    check(bounds.SetMinMax(search[0].min, search[1].min, search[0].max, search[1].max),
          "Invalid spline face interval");
    return restricted;
  }
};

struct FaceSearchDomains {
  bool restrict_to_trims;
  double intersection_tolerance;
  bool used_trim_bounds = false;
};

template<typename Attempt>
auto with_face_search_domains(Attempt &&attempt,
                              double tolerance = smlib_transfer_tolerance)
{
  FaceSearchDomains trimmed{true, tolerance};
  auto result = attempt(trimmed);
  if (!result && trimmed.used_trim_bounds) {
    // Give the solver its original full chart if it cannot certify the
    // bounded attempt. Each attempt builds its own vendor operands.
    FaceSearchDomains full{false, tolerance};
    return attempt(full);
  }
  return result;
}

class SolidInput {
  const bool rounded_solid_;
  bool has_unmapped_sphere_ = false;
  const SmContext &context_;
  const ModelIndex &indices_;
  FaceSearchDomains &search_domains_;
  std::unique_ptr<SmBrepData> data_;
  std::map<Id, ULONG> vertices_;
  std::map<Id, LocalEdge> edges_;

  ULONG add_vertex(Id id)
  {
    const auto [it, inserted] = vertices_.try_emplace(id, data_->m_vVertices.GetSize());
    if (inserted) {
      SmVertexData record;
      record.m_sZoneTol3d = data_->m_sZoneTol3d;
      record.m_vPoint = smlib_point<SmPoint3d>(indices_.vertices.at(id)->position);
      data_->m_vVertices.Add(record);
    }
    return it->second;
  }

  LocalEdge &add_edge(const Edge &edge, const Curve &authored)
  {
    const Curve shape = rounded_solid_ ? rounded_solid_edge(authored,
                                                            std::min(edge.start, edge.end),
                                                            std::max(edge.start, edge.end)) :
                                         authored;
    const double scale = shape.kind == CurveKind::Line ? length(shape.u) : 1.0;
    const auto [it, inserted] = edges_.try_emplace(edge.id,
                                                   LocalEdge{data_->m_vEdges.GetSize(), scale});
    if (!inserted) {
      return it->second;
    }
    SmEdgeData record;
    record.m_lUserIndex1 = vendor_id(edge.id);
    record.m_sZoneTol3d = data_->m_sZoneTol3d;
    record.m_lCurve = data_->m_v3DCurves.GetSize();
    const bool forward = edge.start < edge.end;
    record.m_lStartVertex = add_vertex(edge.vertices[forward ? 0 : 1]);
    record.m_lEndVertex = add_vertex(edge.vertices[forward ? 1 : 0]);
    record.m_vInterval.SetMinMax(scale * std::min(edge.start, edge.end),
                                 scale * std::max(edge.start, edge.end));
    if (shape.kind == CurveKind::Line) {
      SmLine *line = nullptr;
      check(SmLine::CreateCanonical(context_,
                                    smlib_point<SmPoint3d>(shape.origin),
                                    smlib_point<SmVector3d>(shape.u / scale),
                                    line),
            "Input line");
      data_->m_v3DCurves.Add(line);
    }
    else if (shape.kind == CurveKind::BSpline) {
      data_->m_v3DCurves.Add(make_spline_curve(context_, *shape.spline, false).release());
    }
    else
      throw std::runtime_error("Unsupported input edge");
    data_->m_vEdges.Add(record);
    return it->second;
  }

  void add_loop(const std::vector<Coedge> &ring,
                bool outer,
                const Surface &chart,
                ChartBounds &bounds,
                bool reverse_unmapped = false)
  {
    std::vector<PreparedUse> uses;
    uses.reserve(ring.size());
    Vec3 first, previous;
    size_t samples = 0;
    double area = 0;
    const auto sample = [&](const Curve &trim, double t) {
      const Vec3 p = evaluate(trim, t);
      if (samples++) {
        area += cross(previous - first, p - first).z;
      }
      else
        first = p;
      previous = p;
    };
    for (const Coedge &use : ring) {
      const Edge &edge = *indices_.edges.at(use.edge);
      const Curve &spatial = *indices_.curves.at(edge.curve);
      auto &local = add_edge(edge, spatial);
      const double lo = std::min(edge.start, edge.end), hi = std::max(edge.start, edge.end);
      const bool forward = (edge.start < edge.end) != use.reversed;
      if (chart.kind == SurfaceKind::Sphere) {
        uses.push_back({&local, forward, nullptr});
        continue;
      }
      const Curve trim = chart.kind == SurfaceKind::Plane ?
                             project_plane_trim(
                                 rounded_solid_ ? rounded_solid_edge(spatial, lo, hi) : spatial,
                                 chart) :
                             *use.parameter_curve;
      for (int i = 0; i < 8; ++i) {
        sample(trim, std::lerp(forward ? lo : hi, forward ? hi : lo, double(i) / 8));
      }
      if (trim.kind == CurveKind::BSpline) {
        ensure_clamped(trim.spline->knots, trim.spline->degree + 1, trim.spline->poles.size());
      }
      auto clipped = trim_authored(trim, lo, hi);
      for (double &knot : clipped.knots) {
        knot *= local.scale;
      }
      if (chart.kind == SurfaceKind::BSpline) {
        if (search_domains_.restrict_to_trims) {
          bounds.add_spline_trim(clipped);
        }
      }
      else {
        for (Vec3 pole : clipped.poles) {
          bounds.add(pole);
        }
      }
      uses.push_back({&local, forward, make_spline_curve(context_, clipped, true)});
    }
    if (uses.empty() || (chart.kind != SurfaceKind::Sphere &&
                          (!std::isfinite(area) || area == 0))) {
      throw std::runtime_error("Unresolved input boundary sense");
    }
    if (chart.kind == SurfaceKind::Sphere ?
        reverse_unmapped : (area > 0) != outer) {
      std::reverse(uses.begin(), uses.end());
      for (PreparedUse &use : uses) {
        use.forward = !use.forward;
      }
    }
    SmLoopData loop;
    loop.m_lLoopType = 0;
    loop.m_lStartEU = data_->m_vEdgeuses.GetSize();
    loop.m_lNumEU = uses.size();
    const ULONG ring_index = data_->m_vLoops.GetSize();
    for (auto &use : uses) {
      const long index = data_->m_vEdgeuses.GetSize();
      auto &edge = *use.local_edge;
      long &slot = edge.uses[edge.uses[0] == -1 ? 0 : 1];
      if (slot != -1) {
        throw std::runtime_error("More than two input uses of an edge");
      }
      slot = index;
      SmEUData record;
      record.m_lEUType = 0;
      record.m_lEdge = edge.index;
      record.m_lLoop = ring_index;
      record.m_bOrientation = use.forward ? TRUE : FALSE;
      if (use.shape) {
        record.m_lUVCurve = data_->m_vUVCurves.GetSize();
        data_->m_vUVCurves.Add(use.shape.release());
      }
      data_->m_vEdgeuses.Add(record);
    }
    data_->m_vLoops.Add(loop);
  }

  Surface ruled_chart(const Surface &source, Face &face)
  {
    const Curve &first = *indices_.curves.at(source.curve);
    const Curve &last = *indices_.curves.at(source.other_curve);
    if (first.kind != CurveKind::RationalQuadratic || last.kind != CurveKind::RationalQuadratic ||
        face.outer.size() != 4 || !face.holes.empty() || source.start < 0 || source.end > 1 ||
        !(source.start < source.end))
    {
      throw std::runtime_error("Unsupported rounded strip");
    }

    // Corresponding rational profiles share one denominator. Interpolate
    // their homogeneous poles linearly to represent the original ruled surface.
    RationalBSplineSurface result;
    result.u_degree = 2;
    result.v_degree = 1;
    result.u_count = 3;
    result.v_count = 2;
    result.u_knots = {0, 0, 0, 1, 1, 1};
    result.v_knots = {0, 0, 1, 1};
    const auto add_profile = [&](const Curve &profile, bool reversed) {
      std::array poles{profile.origin, profile.u, profile.v};
      std::array weights{profile.w.x, profile.w.y, profile.w.z};
      if (reversed) {
        std::ranges::reverse(poles);
        std::ranges::reverse(weights);
      }
      result.poles.insert(result.poles.end(), poles.begin(), poles.end());
      result.weights.insert(result.weights.end(), weights.begin(), weights.end());
    };
    add_profile(first, source.reverse_first);
    add_profile(last, source.reverse_second);
    if (!std::equal(result.weights.begin(), result.weights.begin() + 3, result.weights.begin() + 3)) {
      throw std::runtime_error("Rounded strip profiles need matching weights");
    }

    const std::array<Vec3, 4> corners{{{source.start, 0, 0},
                                       {source.end, 0, 0},
                                       {source.end, 1, 0},
                                       {source.start, 1, 0}}};
    for (size_t i = 0; i < corners.size(); ++i) {
      Coedge &use = face.outer[i];
      const Edge &rim = *indices_.edges.at(use.edge);
      const size_t next = (i + 1) % corners.size();
      const Vec3 start = corners[use.reversed ? next : i];
      const Vec3 end = corners[use.reversed ? i : next];
      const Vec3 slope = (end - start) / (rim.end - rim.start);
      use.parameter_curve = std::make_shared<const Curve>(
          Curve{0, CurveKind::Line, start - slope * rim.start, slope});
    }
    const auto spline = bspline_surface(result);
    if (!spline) {
      throw std::runtime_error("Invalid rounded strip support");
    }
    return *spline;
  }

  void add_face(const Face &original_face)
  {
    Face source_face = original_face;
    Surface chart = *indices_.surfaces.at(source_face.surface);
    if (rounded_solid_ && chart.kind == SurfaceKind::Ruled) {
      chart = ruled_chart(chart, source_face);
    }
    if (chart.kind == SurfaceKind::Plane) {
      chart = orthonormal_plane(chart);
    }
    else if (chart.kind != SurfaceKind::BSpline &&
             !(rounded_solid_ && chart.kind == SurfaceKind::Sphere)) {
      throw std::runtime_error("Unsupported input support");
    }
    SmFaceData record;
    record.m_lUserIndex1 = vendor_id(source_face.id);
    record.m_lSurface = data_->m_vSurfaces.GetSize();
    record.m_sZoneTol3d = data_->m_sZoneTol3d;
    record.m_lStartLoop = data_->m_vLoops.GetSize();
    record.m_lNumLoops = 1 + source_face.holes.size();
    ChartBounds bounds;
    add_loop(source_face.outer, true, chart, bounds, source_face.orientation < 0);
    for (const auto &hole : source_face.holes) {
      add_loop(hole, false, chart, bounds);
    }
    if (chart.kind == SurfaceKind::Plane) {
      bounds.apply(record.m_vUVDomain);
      SmAxis2Placement frame;
      frame.SetCanonical(smlib_point<SmPoint3d>(chart.origin),
                         smlib_point<SmVector3d>(chart.u),
                         smlib_point<SmVector3d>(chart.v));
      SmPlane *plane = nullptr;
      check(SmPlane::CreateCanonical(context_, frame, plane), "Input plane");
      data_->m_vSurfaces.Add(plane);
      check(plane->AdjustSTEPUVDomain(record.m_vUVDomain), "Input plane domain");
    }
    else if (chart.kind == SurfaceKind::Sphere) {
      has_unmapped_sphere_ = true;
      const double radius = length(chart.u);
      if (!(radius > 0 && std::isfinite(radius))) {
        throw std::runtime_error("Invalid spherical face radius");
      }
      const double frame_tolerance = 128 * std::numeric_limits<double>::epsilon();
      const Vec3 u = chart.u / radius, v = chart.v / radius, w = chart.w / radius;
      if (std::abs(length(v) - 1.0) > frame_tolerance ||
          std::abs(length(w) - 1.0) > frame_tolerance ||
          std::max({std::abs(dot(u, v)), std::abs(dot(v, w)), std::abs(dot(w, u))}) >
              frame_tolerance)
      {
        throw std::runtime_error("SMLib spherical face needs an orthogonal uniform frame");
      }
      // Place the octant well away from the spherical chart's seam and poles.
      const Vec3 radial = u + v + w;
      const Vec3 x0 = radial / length(radial);
      const Vec3 tangent = cross(x0, u);
      const Vec3 x = tangent / length(tangent);
      SmAxis2Placement frame;
      frame.SetCanonical(smlib_point<SmPoint3d>(chart.origin),
                         smlib_point<SmVector3d>(x),
                         smlib_point<SmVector3d>(x0));
      SmSphere *sphere = nullptr;
      check(SmSphere::CreateCanonical(context_, frame, radius, sphere), "Input sphere");
      record.m_vUVDomain = sphere->GetNaturalUVDomain();
      data_->m_vSurfaces.Add(sphere);
    }
    else {
      const auto domain = spline_domain(*chart.spline);
      if (!domain)
        throw std::runtime_error("Invalid spline domain");
      search_domains_.used_trim_bounds |= bounds.apply_spline(
          record.m_vUVDomain, *domain, search_domains_.restrict_to_trims);
      data_->m_vSurfaces.Add(make_spline_surface(context_, *chart.spline));
    }
    data_->m_vFaces.Add(record);
  }

 public:
  SolidInput(const SmContext &context,
             const ModelIndex &indices,
             FaceSearchDomains &search_domains,
             bool rounded_solid = false)
      : rounded_solid_(rounded_solid),
        context_(context),
        indices_(indices),
        search_domains_(search_domains),
        data_(new(context) SmBrepData(UNSURE, SM_DS_USD))
  {
    SmXSectTol3d tolerance(search_domains_.intersection_tolerance);
    data_->m_sZoneTol3d = SmTol::GetZoneTol3d(tolerance);
    data_->m_sApproxTol3d = SmTol::GetApproxTol3d(tolerance);
  }

  std::unique_ptr<SmBrep> build(std::span<const Id> faces)
  {
    data_->m_lNumRegions = 2;
    data_->m_vRegions.SetSize(2);
    data_->m_vShells.SetSize(2);
    data_->m_vFaceuses.SetSize(2 * faces.size());
    for (Id id : faces) {
      add_face(*indices_.faces.at(id));
    }

    // Each edge is shared by two faces. Each face in the SMLib representation
    // has an upper and lower half, including the use incident to the void.
    for (const auto &[id, edge] : edges_) {
      if (edge.uses[0] < 0 || edge.uses[1] < 0) {
        throw std::runtime_error("Open SMLib boundary");
      }
      const auto radial_entry = [&](long index) {
        return data_->m_vEdgeuses[index].m_bOrientation == FALSE ? index : -index - 1;
      };
      for (int i = 0; i < 2; ++i) {
        const long index = edge.uses[i], next = radial_entry(edge.uses[1 - i]);
        auto &use = data_->m_vEdgeuses[index];
        const bool upper = radial_entry(index) >= 0;
        use.m_lNextEU = upper ? -index - 1 : next;
        use.m_lMateNextEU = upper ? next : index;
      }
      data_->m_vEdges[edge.index].m_lPrimEU = radial_entry(edge.uses[0]);
    }
    for (int side = 0; side < 2; ++side) {
      auto &region = data_->m_vRegions[side];
      region.m_lStartShell = side;
      region.m_lNumShells = 1;
      region.m_bIsVoidFlag = side == 0 ? TRUE : FALSE;
      auto &shell = data_->m_vShells[side];
      shell.m_lShellType = 0;
      shell.m_lFaceuseStart = side * faces.size();
      shell.m_lNumFaceuses = faces.size();
      for (size_t i = 0; i < faces.size(); ++i) {
        auto &use = data_->m_vFaceuses[side * faces.size() + i];
        use.m_lFace = i;
        const Face &input = *indices_.faces.at(faces[i]);
        const SurfaceKind kind = indices_.surfaces.at(input.surface)->kind;
        const bool forward = kind == SurfaceKind::Sphere || input.orientation > 0;
        use.m_bOrientation = forward == (side == 0) ? TRUE : FALSE;
      }
    }
    SmTArray<SmAttribute *> attributes;
    auto solid = std::unique_ptr<SmBrep>(new (context_) SmBrep());
    check(solid->MakeTopologyFromData(
              data_.get(), attributes, FALSE, FALSE, TRUE, FALSE, FALSE, FALSE),
          "Solid topology");
    if (has_unmapped_sphere_) {
      SmTArray<SmFace *> built_faces;
      solid->GetFaces(built_faces);
      for (ULONG i = 0; i < built_faces.GetSize(); ++i) {
        SmFace &face = *built_faces[i];
        if (!dynamic_cast<const SmSphere *>(face.GetSurface())) {
          continue;
        }
        double mean_surface, max_surface, mean_vertex, max_vertex, mean_uv, max_uv;
        check(face.CreateUVTrimCurves(FALSE,
                                      nullptr,
                                      nullptr,
                                      mean_surface,
                                      max_surface,
                                      mean_vertex,
                                      max_vertex,
                                      mean_uv,
                                      max_uv),
              "Build spherical trims");
        if (!(max_surface <= smlib_transfer_tolerance)) {
          throw std::runtime_error("Spherical trim exceeds the transfer tolerance");
        }
      }
    }
    if (!solid->IsManifoldSolid() || solid->GetNumFaces() != faces.size()) {
      throw std::runtime_error("Input solid failed closed topology check");
    }
    return solid;
  }
};

void complete_spline_trims(SmBrep &result,
                           SmBrepData &records,
                           SmTArray<SmAttribute *> &attributes)
{
  std::vector<SmFace *> pending;
  for (ULONG i = 0; i < records.m_vFaces.GetSize(); ++i) {
    const auto &face = records.m_vFaces[i];
    const auto *surface = records.m_vSurfaces[face.m_lSurface];
    if (dynamic_cast<const SmPlane *>(surface)) {
      continue;
    }
    const auto missing_trim = [&](const SmLoopData &loop) {
      for (ULONG j = 0; j < loop.m_lNumEU; ++j) {
        const auto &use = records.m_vEdgeuses[loop.m_lStartEU + j];
        if (use.m_lUVCurve >= records.m_vUVCurves.GetSize()) {
          return true;
        }
      }
      return false;
    };
    for (ULONG l = 0; l < face.m_lNumLoops; ++l) {
      if (missing_trim(records.m_vLoops[face.m_lStartLoop + l])) {
        pending.push_back(face.m_pFace);
        break;
      }
    }
  }
  if (pending.empty()) {
    return;
  }
  // Readout borrows the kernel's existing curves. Discard it before creating
  // any missing chart trims, then collect the new curves for native validation.
  records.ReSet();
  attributes.ReSet();
  for (SmFace *face : pending) {
    double mean_surface, max_surface, mean_vertex, max_vertex, mean_uv, max_uv;
    check(face->CreateUVTrimCurves(FALSE,
                                   nullptr,
                                   nullptr,
                                   mean_surface,
                                   max_surface,
                                   mean_vertex,
                                   max_vertex,
                                   mean_uv,
                                   max_uv),
          "SMLib chart trims");
  }
  check(records.FromBrep(result, attributes), "Read SMLib result trims");
}

struct ImprintedPartition {
  Model model;
  std::vector<Id> outside;
  std::vector<Id> inside;
  std::vector<Id> caps;
  std::vector<Id> seam_edges;
  std::vector<BooleanFaceSource> origins;
  BooleanDiagnostics diagnostics;
};

bool face_kept_by_intersection(SmFace &face)
{
  const bool keep = face.FindAttribute(SM_AI_BOOLEAN_SAVE);
  const bool remove = face.FindAttribute(SM_AI_BOOLEAN_DELETE);
  if (keep == remove) {
    throw std::runtime_error("Unresolved imprinted face classification");
  }
  return keep;
}

struct ImprintedEdge {
  size_t target;
  size_t cutter;
  bool reversed;
};

std::vector<ImprintedEdge> matched_imprint_edges(const SmBrepData &target,
                                               const SmBrepData &cutter,
                                               SmMerge &merge)
{
  SmTArray<SmEdge *> cut_edges;
  merge.GetIntersectionEdges(cut_edges);
  SmTArray<SmVertex *> cut_vertices;
  merge.GetIntersectionVertices(cut_vertices);
  if (!cut_edges.GetSize()) {
    throw std::runtime_error("SMLib did not find a separating section");
  }
  std::unordered_map<const SmObject *, size_t> target_indices, cutter_indices;
  for (size_t i = 0; i < target.m_vEdges.GetSize(); ++i) {
    target_indices.emplace(target.m_vEdges[i].m_pEdge, i);
  }
  for (size_t i = 0; i < cutter.m_vEdges.GetSize(); ++i) {
    cutter_indices.emplace(cutter.m_vEdges[i].m_pEdge, i);
  }
  const auto &intersector = merge.GetTopologyIntersector();
  SmTArray<SmObject *> coincident_faces;
  intersector.GetMappedBrepObjects(SmFace_TYPE, coincident_faces);
  if (coincident_faces.GetSize()) {
    throw std::runtime_error("Coincident faces require native cut ownership");
  }
  std::unordered_map<size_t, size_t> vertex_mates;
  std::unordered_map<size_t, unsigned> degrees;
  std::unordered_set<size_t> cutter_vertices, target_edges, cutter_edges;
  std::vector<ImprintedEdge> matched;
  matched.reserve(cut_edges.GetSize());
  for (ULONG i = 0; i < cut_edges.GetSize(); ++i) {
    SmEdge *edge = cut_edges[i];
    const size_t a = target_indices.at(edge);
    const size_t b = cutter_indices.at(intersector.GetOtherMate(edge));
    if (!target_edges.insert(a).second || !cutter_edges.insert(b).second) {
      throw std::runtime_error("Imprinted edges do not have unique mates");
    }
    const auto &a_edge = target.m_vEdges[a];
    const auto &b_edge = cutter.m_vEdges[b];
    const std::array a_vertices{a_edge.m_lStartVertex, a_edge.m_lEndVertex};
    const std::array b_vertices{b_edge.m_lStartVertex, b_edge.m_lEndVertex};
    if (std::max(a_vertices[0], a_vertices[1]) >= target.m_vVertices.GetSize() ||
        std::max(b_vertices[0], b_vertices[1]) >= cutter.m_vVertices.GetSize())
    {
      throw std::runtime_error("Imprinted edge vertex is missing");
    }
    const auto *start_mate = intersector.GetOtherMate(target.m_vVertices[a_vertices[0]].m_pVertex);
    const bool reversed = start_mate != cutter.m_vVertices[b_vertices[0]].m_pVertex;
    for (size_t j = 0; j < 2; ++j) {
      const size_t a_index = a_vertices[j], b_index = b_vertices[j ^ reversed];
      const auto &from = target.m_vVertices[a_index], &to = cutter.m_vVertices[b_index];
      const double distance = length(blender_point(from.m_vPoint) - blender_point(to.m_vPoint));
      if (intersector.GetOtherMate(from.m_pVertex) != to.m_pVertex ||
          !(distance <= smlib_transfer_tolerance))
      {
        throw std::runtime_error("Imprinted edge endpoints do not correspond");
      }
      const auto [entry, inserted] = vertex_mates.emplace(a_index, b_index);
      if (!inserted && entry->second != b_index) {
        throw std::runtime_error("Imprinted edges disagree on a shared endpoint");
      }
      if (inserted && !cutter_vertices.insert(b_index).second) {
        throw std::runtime_error("Multiple imprinted vertices share a mate");
      }
      ++degrees[a_index];
    }
    matched.push_back({a, b, reversed});
  }
  if (cut_vertices.GetSize() != vertex_mates.size() ||
      !std::ranges::all_of(degrees, [](const auto &entry) { return entry.second == 2; }))
  {
    throw std::runtime_error("SMLib section has isolated points or open or branching seams");
  }
  std::unordered_set<const SmVertex *> seam_vertices;
  for (const auto &mate : vertex_mates) {
    seam_vertices.insert(target.m_vVertices[mate.first].m_pVertex);
  }
  for (ULONG i = 0; i < cut_vertices.GetSize(); ++i) {
    if (!seam_vertices.erase(cut_vertices[i])) {
      throw std::runtime_error("SMLib section has an unmatched intersection vertex");
    }
  }
  return matched;
}

Curve retime_imprinted_trim(RationalBSplineCurve chart,
                            const Edge &from,
                            const Edge &to,
                            const bool reversed)
{
  if (reversed) {
    std::reverse(chart.knots.begin(), chart.knots.end());
    std::reverse(chart.weights.begin(), chart.weights.end());
    std::reverse(chart.poles.begin(), chart.poles.end());
  }
  for (double &knot : chart.knots) {
    const double offset = reversed ? from.end - knot : knot - from.start;
    knot = std::lerp(to.start, to.end, offset / (from.end - from.start));
  }
  return checked_spline(std::move(chart));
}

void merge_imprinted_models(Model &target,
                            Model cutter,
                            const std::span<const ImprintedEdge> matches,
                            const std::span<const Id> cutter_cuts,
                            std::vector<Id> &seam_edges)
{
  std::unordered_map<Id, ImprintedEdge> edge_mates;
  std::unordered_map<Id, Id> vertex_mates;
  for (const ImprintedEdge &match : matches) {
    const Edge &from = target.edges[match.target], &to = cutter.edges[match.cutter];
    edge_mates.emplace(from.id, match);
    for (size_t j = 0; j < 2; ++j) {
      vertex_mates.emplace(from.vertices[j], to.vertices[j ^ match.reversed]);
    }
    seam_edges.push_back(to.id);
  }
  if (!cutter_cuts.empty()) {
    const IdIndex<Face> cut_faces(cutter.faces);
    std::unordered_map<Id, unsigned> cap_uses;
    const auto count = [&](const std::vector<Coedge> &loop) {
      for (const Coedge &use : loop) {
        ++cap_uses[use.edge];
      }
    };
    for (const Id id : cutter_cuts) {
      const Face &face = *cut_faces.at(id);
      count(face.outer);
      for (const auto &hole : face.holes) {
        count(hole);
      }
    }
    for (const Id id : seam_edges) {
      if (cap_uses[id] != 1) {
        throw std::runtime_error("A split seam does not bound exactly one cutter cap");
      }
    }
  }

  const IdIndex<Edge> old_edges(target.edges);
  const IdIndex<Surface> target_supports(target.surfaces);
  const IdIndex<Curve> cutter_curves(cutter.curves);
  for (Face &face : target.faces) {
    const Surface &support = *target_supports.at(face.surface);
    const auto retime = [&](std::vector<Coedge> &loop) {
      for (Coedge &use : loop) {
        const auto mate = edge_mates.find(use.edge);
        if (mate == edge_mates.end()) {
          continue;
        }
        const Edge &from = *old_edges.at(use.edge), &to = cutter.edges[mate->second.cutter];
        const bool reversed = mate->second.reversed;
        if (support.kind == SurfaceKind::Plane) {
          use.parameter_curve = std::make_shared<const Curve>(
              project_plane_trim(*cutter_curves.at(to.curve), support));
        }
        else if (reversed || from.start != to.start || from.end != to.end) {
          auto chart = trim_authored(*use.parameter_curve, from.start, from.end);
          use.parameter_curve = std::make_shared<const Curve>(
              retime_imprinted_trim(std::move(chart), from, to, reversed));
        }
        use.edge = to.id;
        use.reversed ^= reversed;
      }
    };
    retime(face.outer);
    for (auto &hole : face.holes) {
      retime(hole);
    }
  }
  std::erase_if(target.edges, [&](const Edge &edge) { return edge_mates.contains(edge.id); });
  for (Edge &edge : target.edges) {
    for (Id &vertex : edge.vertices) {
      if (const auto mate = vertex_mates.find(vertex); mate != vertex_mates.end()) {
        vertex = mate->second;
      }
    }
  }
  std::erase_if(target.vertices, [&](const Vertex &v) { return vertex_mates.contains(v.id); });
  const auto append = [](auto &a, auto &b) {
    a.insert(a.end(), std::make_move_iterator(b.begin()), std::make_move_iterator(b.end()));
  };
  append(target.vertices, cutter.vertices);
  append(target.curves, cutter.curves);
  append(target.edges, cutter.edges);
  append(target.surfaces, cutter.surfaces);
  append(target.faces, cutter.faces);
  target.next_id = cutter.next_id;
}

struct SectionTrim {
  const SmFaceData *face;
  const SmEUData *use;
};

using SectionTrims = std::unordered_map<size_t, std::vector<SectionTrim>>;

SectionTrims section_trims(const SmBrepData &records,
                           const std::span<const ImprintedEdge> matches,
                           size_t ImprintedEdge::*edge_index)
{
  SectionTrims result;
  for (const ImprintedEdge &match : matches) {
    result.try_emplace(match.*edge_index);
  }
  for (ULONG i = 0; i < records.m_vFaces.GetSize(); ++i) {
    const auto &face = records.m_vFaces[i];
    for (ULONG j = 0; j < face.m_lNumLoops; ++j) {
      const auto &loop = records.m_vLoops[face.m_lStartLoop + j];
      if (loop.m_lLoopType != 0) {
        continue;
      }
      for (ULONG k = 0; k < loop.m_lNumEU; ++k) {
        const auto &use = records.m_vEdgeuses[loop.m_lStartEU + k];
        if (const auto entry = result.find(use.m_lEdge); entry != result.end()) {
          entry->second.push_back({&face, &use});
        }
      }
    }
  }
  return result;
}

struct SectionTrimProof {
  Surface support;
  Curve parameters;
};

std::optional<SectionTrimProof> prepare_section_trim(const SmBrepData &records,
                                                     const SectionTrim &trim,
                                                     const ModelIndex &source,
                                                     const Curve &spatial,
                                                     const Edge &section,
                                                     const bool reversed)
try {
  const Surface &authored = *source.surfaces.at(
      source.faces.at(trim.face->m_lUserIndex1)->surface);
  if (trim.face->m_lSurface >= records.m_vSurfaces.GetSize()) {
    return {};
  }
  const auto *vendor_surface = records.m_vSurfaces[trim.face->m_lSurface];
  if (authored.kind == SurfaceKind::Plane) {
    if (!dynamic_cast<const SmPlane *>(vendor_surface)) {
      return {};
    }
    Surface plane = orthonormal_plane(authored);
    Curve parameters = project_plane_trim(spatial, plane);
    return SectionTrimProof{std::move(plane), std::move(parameters)};
  }

  if (!vendor_surface || trim.use->m_lUVCurve >= records.m_vUVCurves.GetSize()) {
    return {};
  }
  const auto *uv = dynamic_cast<const SmBSplineCurve *>(records.m_vUVCurves[trim.use->m_lUVCurve]);
  if (!uv) {
    return {};
  }
  Surface support = read_face_surface(*vendor_surface, authored);
  const auto &interval = records.m_vEdges[trim.use->m_lEdge].m_vInterval;
  const Edge original_edge{0, 0, {}, interval.GetMin(), interval.GetMax()};
  if (!std::isfinite(original_edge.start) || !std::isfinite(original_edge.end) ||
      original_edge.end <= original_edge.start)
  {
    return {};
  }
  auto chart = trim_spline(*uv, original_edge.start, original_edge.end, true);
  return SectionTrimProof{
      std::move(support),
      retime_imprinted_trim(std::move(chart), original_edge, section, reversed)};
}
catch (const std::runtime_error &) {
  /* The other coedge may carry the original chart for the same authored face. */
  return {};
}

struct SectionSideProof {
  std::array<std::optional<SectionTrimProof>, 2> trims;
  bool same_face;
};

SectionSideProof prepare_section_side(const SmBrepData &records,
                                      const std::vector<SectionTrim> &trims,
                                      const std::unordered_set<Id> &authored_faces,
                                      const ModelIndex &source,
                                      const Curve &spatial,
                                      const Edge &section,
                                      const bool reversed)
{
  if (trims.size() != 2 || !authored_faces.contains(trims[0].face->m_lUserIndex1) ||
      !authored_faces.contains(trims[1].face->m_lUserIndex1))
  {
    throw std::runtime_error("SMLib section edge has no complete authored-face provenance");
  }
  return {{prepare_section_trim(records, trims[0], source, spatial, section, reversed),
           prepare_section_trim(records, trims[1], source, spatial, section, reversed)},
          trims[0].face->m_lUserIndex1 == trims[1].face->m_lUserIndex1};
}

bool verify_section_side(const SectionSideProof &side, const Curve &spatial, const Edge &section)
{
  const auto verified = [&](const std::optional<SectionTrimProof> &trim) {
    return trim && check_parameter_curve(
                       spatial, trim->parameters, trim->support, section, smlib_transfer_tolerance)
                           .status == ParameterCurveStatus::Verified;
  };
  /* A face split by the imprint often appears on both sides of an edge. A
   * verified map on each distinct authored face is sufficient for a wire. */
  const bool first = verified(side.trims[0]);
  return side.same_face ? first || verified(side.trims[1]) : first && verified(side.trims[1]);
}

Model read_verified_section(const Model &source,
                            const ModelIndex &indices,
                            const std::span<const Id> first,
                            const std::span<const Id> second,
                            const SmBrepData &target,
                            const SmBrepData &cutter,
                            std::vector<ImprintedEdge> matches)
{
  const auto target_trims = section_trims(target, matches, &ImprintedEdge::target);
  const auto cutter_trims = section_trims(cutter, matches, &ImprintedEdge::cutter);
  const std::unordered_set<Id> target_faces(first.begin(), first.end());
  const std::unordered_set<Id> cutter_faces(second.begin(), second.end());
  std::ranges::sort(matches, {}, &ImprintedEdge::cutter);
  Model wire;
  wire.next_id = source.next_id;
  if (matches.size() >= (std::numeric_limits<Id>::max() - wire.next_id) / 4) {
    throw std::runtime_error("SMLib section exhausted native identities");
  }

  std::unordered_map<size_t, Id> vertex_ids;
  std::vector<std::array<SectionSideProof, 2>> proofs;
  proofs.reserve(matches.size());
  wire.edges.reserve(matches.size());
  wire.curves.reserve(matches.size());
  const auto wire_vertex = [&](size_t index, Vec3 point) {
    const auto [entry, inserted] = vertex_ids.try_emplace(index, wire.next_id);
    if (inserted) {
      wire.vertices.push_back({wire.next_id++, point});
    }
    return entry->second;
  };
  for (const ImprintedEdge &match : matches) {
    const auto &record = cutter.m_vEdges[match.cutter];
    const double start = record.m_vInterval.GetMin(), end = record.m_vInterval.GetMax();
    if (record.m_lCurve >= cutter.m_v3DCurves.GetSize() || !cutter.m_v3DCurves[record.m_lCurve] ||
        !std::isfinite(start) || !std::isfinite(end) || end <= start)
    {
      throw std::runtime_error("Invalid SMLib section curve range");
    }
    const Vec3 from = blender_point(cutter.m_vVertices[record.m_lStartVertex].m_vPoint);
    const Vec3 to = blender_point(cutter.m_vVertices[record.m_lEndVertex].m_vPoint);
    const SmCurve &vendor_curve = *cutter.m_v3DCurves[record.m_lCurve];
    const Curve *previous = unchanged_edge(
        indices, record.m_lUserIndex1, vendor_curve, start, end, from, to);
    Curve spatial = previous ? *previous : read_edge_curve(vendor_curve, start, end, from, to);
    Edge section{0, 0, {}, start, end};
    proofs.push_back({prepare_section_side(target,
                                           target_trims.at(match.target),
                                           target_faces,
                                           indices,
                                           spatial,
                                           section,
                                           match.reversed),
                      prepare_section_side(cutter,
                                           cutter_trims.at(match.cutter),
                                           cutter_faces,
                                           indices,
                                           spatial,
                                           section,
                                           false)});
    section.vertices = {wire_vertex(record.m_lStartVertex, from),
                        wire_vertex(record.m_lEndVertex, to)};
    spatial.id = wire.next_id++;
    section.curve = spatial.id;
    section.id = wire.next_id++;
    wire.curves.push_back(std::move(spatial));
    wire.edges.push_back(section);
  }

  // Only native curve and surface values cross threads. SMLib stays under its context lock.
  std::vector<uint8_t> accepted(proofs.size());
  blender::threading::parallel_for(
      blender::IndexRange(proofs.size()), 1, [&](blender::IndexRange range) {
        for (const int64_t i : range) {
          accepted[i] = verify_section_side(proofs[i][0], wire.curves[i], wire.edges[i]) &&
                        verify_section_side(proofs[i][1], wire.curves[i], wire.edges[i]);
        }
      });
  if (!std::ranges::all_of(accepted, [](uint8_t value) { return value != 0; })) {
    throw std::runtime_error("SMLib section curve could not be verified on its authored faces");
  }
  return wire;
}

std::optional<ImprintedPartition> imprint_partition(const Model &source,
                                                    const std::span<const Id> first,
                                                    const std::span<const Id> second,
                                                    const bool classify,
                                                    FaceSearchDomains &search_domains)
{
  ImprintedPartition partition;
  auto &diagnostics = partition.diagnostics;
  diagnostics.path = BooleanPath::SMLib;
  diagnostics.first_face_count = first.size();
  diagnostics.second_face_count = second.size();
  auto started = Clock::now();
  const auto stage = [&](const BooleanStage id) {
    const auto end = Clock::now();
    diagnostics.timings.push_back(
        {id, std::chrono::duration<double, std::milli>(end - started).count()});
    started = end;
  };
  const ModelIndex indices(source);
  bool has_spline = false;
  std::unordered_set<Id> operand_faces;
  for (const auto ids : {first, second}) {
    if (ids.empty()) {
      return {};
    }
    for (const Id id : ids) {
      if (!operand_faces.insert(id).second) {
        return {};
      }
      const auto kind = indices.surfaces.at(indices.faces.at(id)->surface)->kind;
      if (kind != SurfaceKind::Plane && kind != SurfaceKind::BSpline) {
        return {};
      }
      has_spline |= kind == SurfaceKind::BSpline;
    }
  }
  if (!has_spline) {
    return {};
  }
  const auto a = assemble_native_faces(source, first, true);
  const auto b = assemble_native_faces(source, second, true);
  if (!a || !b || a->shells.size() != 1 || b->shells.size() != 1) {
    return {};
  }

  const std::scoped_lock vendor_lock(smlib_context_mutex);
  const auto &context = *SmApiGetOrCreateContext();
  auto target = SolidInput{context, indices, search_domains}.build(first);
  auto cutter = SolidInput{context, indices, search_domains}.build(second);
  stage(BooleanStage::Preparation);
  SmMergeOptions options(FALSE, FALSE, FALSE, classify ? TRUE : FALSE, TRUE);
  SmMerge merge(context, target.get(), cutter.get(), 0, 0, &options);
  SmBrep *result = nullptr;
  check(merge.ManifoldBoolean(classify ? SM_BO_INTERSECTION : SM_BO_IMPRINT, result),
        "SMLib imprint");
  stage(BooleanStage::AnalyticSolve);
  if (result != target.get() || !target->IsManifoldSolid() || !cutter->IsManifoldSolid()) {
    return {};
  }
  SmBrepData target_records, cutter_records;
  SmTArray<SmAttribute *> target_attributes, cutter_attributes;
  check(target_records.FromBrep(*target, target_attributes), "Read imprinted target");
  check(cutter_records.FromBrep(*cutter, cutter_attributes), "Read imprinted cutter");
  complete_spline_trims(*target, target_records, target_attributes);
  complete_spline_trims(*cutter, cutter_records, cutter_attributes);
  auto matches = matched_imprint_edges(target_records, cutter_records, merge);
  if (!classify) {
    try {
      // Section publishes only the intersection wire. Check it against the original
      // faces before reconstructing temporary trimmed bodies.
      partition.model = read_verified_section(
          source, indices, first, second, target_records, cutter_records, matches);
      stage(BooleanStage::Reconstruction);
      return partition;
    }
    catch (const std::runtime_error &) {
      // Full reconstruction can restore original parameterizations of inherited trims.
    }
  }
  partition.model = convert_result(
      target_records, source, indices, operand_faces, partition.origins);
  Model caps = convert_result(
      cutter_records, source, indices, operand_faces, partition.origins, partition.model.next_id);
  if (classify) {
    for (size_t i = 0; i < partition.model.faces.size(); ++i) {
      auto &faces = face_kept_by_intersection(*target_records.m_vFaces[i].m_pFace) ?
                        partition.inside :
                        partition.outside;
      faces.push_back(partition.model.faces[i].id);
    }
    for (size_t i = 0; i < caps.faces.size(); ++i) {
      if (face_kept_by_intersection(*cutter_records.m_vFaces[i].m_pFace)) {
        partition.caps.push_back(caps.faces[i].id);
      }
    }
    if (partition.inside.empty() || partition.outside.empty() || partition.caps.empty()) {
      return {};
    }
    // Only these cutter faces can be part of either output piece.
    const std::unordered_set<Id> retained_caps(partition.caps.begin(), partition.caps.end());
    std::erase_if(caps.faces, [&](const Face &face) { return !retained_caps.contains(face.id); });
    blender::solid::detail::rebase_face_groups(caps);
  }
  merge_imprinted_models(
      partition.model, std::move(caps), matches, partition.caps, partition.seam_edges);
  stage(BooleanStage::Reconstruction);
  return partition;
}

void trace_imprint_declined(const std::exception &failure)
{
  const char *trace = std::getenv("BLENDER_SOLID_BOOLEAN_TRACE");
  if (trace && trace[0] != '\0' && std::string_view(trace) != "0") {
    std::fprintf(stderr, "SMLib imprint declined: %s\n", failure.what());
  }
}

}  // namespace

namespace blender::solid::detail {
/** Keep the default tolerance for verified trims. An imported spline cut can
 * carry a slightly larger bound only if its complete curve is proved against
 * the original support. The normal assembled-body checks still run afterward. */
static bool certify_imported_spline_trims(Model &model)
{
  const ModelIndex index(model);
  bool repaired = false;
  for (Face &face : model.faces) {
    const Surface &support = *index.surfaces.at(face.surface);
    if (support.kind != SurfaceKind::BSpline) {
      continue;
    }
    const auto verify_loop = [&](std::vector<Coedge> &loop) {
      for (Coedge &use : loop) {
        if (!use.parameter_curve) {
          return false;
        }
        const Edge &edge = *index.edges.at(use.edge);
        const Curve &spatial = *index.curves.at(edge.curve);
        const auto verify = [&](double tolerance) {
          return verify_source_parameter_curve(
              spatial, *use.parameter_curve, support, edge, tolerance, nullptr, nullptr);
        };
        if (verify(use.parameter_tolerance)) {
          continue;
        }

        // Prove the smallest available bound for this trim alone. Keep the
        // maximum on the order of source fitting error, independent of model size.
        bool certified = false;
        for (const double limit : {2e-9, 4e-9, 8e-9, 1e-8}) {
          if (limit > use.parameter_tolerance && verify(limit)) {
            use.parameter_tolerance = limit;
            certified = true;
            repaired = true;
            break;
          }
        }
        if (!certified) {
          return false;
        }
      }
      return true;
    };
    if (!verify_loop(face.outer) || !std::ranges::all_of(face.holes, verify_loop)) {
      return false;
    }
  }
  return repaired;
}

static auto assemble_imported_solid(Model &model, std::span<const Id> faces, std::string &error)
{
  auto assembled = assemble_native_faces(model, faces, true, &error);
  if (!assembled && certify_imported_spline_trims(model)) {
    error.clear();
    return assemble_native_faces(model, faces, true, &error);
  }
  return assembled;
}

static std::optional<std::array<BooleanResult, 2>> smlib_split(
    const Model &source,
    std::span<const Id> first,
    std::span<const Id> second,
    FaceSearchDomains &search_domains)
try {
  ScopedParameterCurveProofs proofs;
  proofs.enable_parallel_spline_validation();
  auto partition = imprint_partition(source, first, second, true, search_domains);
  if (!partition) {
    return {};
  }
  partition->inside.insert(partition->inside.end(), partition->caps.begin(), partition->caps.end());
  partition->outside.insert(
      partition->outside.end(), partition->caps.begin(), partition->caps.end());
  const auto started = Clock::now();
  std::string error;
  auto inside = assemble_imported_solid(partition->model, partition->inside, error);
  if (!inside) {
    throw std::runtime_error("SMLib inside piece: " + error);
  }
  const std::unordered_set<Id> caps(partition->caps.begin(), partition->caps.end());
  for (Face &face : partition->model.faces) {
    if (caps.contains(face.id)) {
      face.orientation = -face.orientation;
    }
  }
  auto outside = assemble_imported_solid(partition->model, partition->outside, error);
  if (!outside) {
    throw std::runtime_error("SMLib outside piece: " + error);
  }
  std::array<BooleanResult, 2> results;
  const auto finish = [&](BooleanResult &result, Model model, const bool report_partition) {
    std::unordered_set<Id> ids;
    ids.reserve(model.faces.size());
    for (const Face &face : model.faces) {
      ids.insert(face.id);
    }
    for (const BooleanFaceSource &origin : partition->origins) {
      if (ids.contains(origin.face)) {
        result.face_sources.push_back(origin);
      }
    }
    result.status = BooleanStatus::Success;
    result.diagnostics.path = BooleanPath::SMLib;
    result.diagnostics.first_face_count = first.size();
    result.diagnostics.second_face_count = second.size();
    result.diagnostics.result_face_count = model.faces.size();
    if (report_partition) {
      result.diagnostics.timings = partition->diagnostics.timings;
      result.diagnostics.timings.push_back(
          {BooleanStage::OutputValidation,
           std::chrono::duration<double, std::milli>(Clock::now() - started).count()});
    }
    result.model = std::move(model);
  };
  finish(results[0], std::move(outside->model), true);
  finish(results[1], std::move(inside->model), false);
  return results;
}
catch (const std::exception &failure) {
  trace_imprint_declined(failure);
  return {};
}

static std::optional<Model> smlib_section(const Model &source,
                                          const std::span<const Id> first,
                                          const std::span<const Id> second,
                                          FaceSearchDomains &search_domains)
try {
  ScopedParameterCurveProofs proofs;
  proofs.enable_parallel_spline_validation();
  auto partition = imprint_partition(source, first, second, false, search_domains);
  if (!partition) {
    return {};
  }
  std::string error;
  if (!validate_source(partition->model, &error)) {
    throw std::runtime_error("SMLib section correspondence: " + error);
  }
  const char *trace = std::getenv("BLENDER_SOLID_BOOLEAN_TRACE");
  const bool tracing = trace && trace[0] != '\0' && std::string_view(trace) != "0";
  if (partition->model.faces.empty()) {
    if (tracing) {
      std::fprintf(stderr,
                   "SMLib section accepted: %zu analytic edges checked on authored faces\n",
                   partition->model.edges.size());
    }
    return std::move(partition->model);
  }
  const ModelIndex indices(partition->model);
  std::unordered_set<Id> vertices, curves;
  Model wire;
  wire.next_id = partition->model.next_id;
  const std::unordered_set<Id> retained(partition->seam_edges.begin(), partition->seam_edges.end());
  for (const Edge &edge : partition->model.edges) {
    if (!retained.contains(edge.id)) {
      continue;
    }
    wire.edges.push_back(edge);
    if (curves.insert(edge.curve).second) {
      wire.curves.push_back(*indices.curves.at(edge.curve));
    }
    for (const Id vertex : edge.vertices) {
      if (vertices.insert(vertex).second) {
        wire.vertices.push_back(*indices.vertices.at(vertex));
      }
    }
  }
  if (!validate_source(wire, &error)) {
    throw std::runtime_error("SMLib section wire: " + error);
  }
  if (tracing) {
    std::fprintf(stderr, "SMLib section accepted: %zu analytic edges\n", wire.edges.size());
  }
  return wire;
}
catch (const std::exception &failure) {
  trace_imprint_declined(failure);
  return {};
}

static std::optional<BooleanResult> smlib_boolean(
    const Model &source,
    std::span<const Id> first,
    std::span<const Id> second,
    BooleanOperation operation,
    bool preserve_source_faces,
    const BooleanDiagnostics &initial_diagnostics,
    FaceSearchDomains &search_domains,
    bool rounded_solid,
    bool &r_closed_output)
{
  if (first.empty() || second.empty()) {
    return std::nullopt;
  }
  const char *trace = std::getenv("BLENDER_SOLID_BOOLEAN_TRACE");
  BooleanResult output;
  output.diagnostics = initial_diagnostics;
  auto &diagnostics = output.diagnostics;
  diagnostics.path = BooleanPath::SMLib;
  try {
    const auto timed = [&](BooleanStage stage, auto &&work) {
      const auto start = Clock::now();
      auto result = work();
      diagnostics.timings.push_back(
          {stage, std::chrono::duration<double, std::milli>(Clock::now() - start).count()});
      return result;
    };
    const ModelIndex indices(source);
    std::unordered_set<Id> operand_faces;
    operand_faces.reserve(first.size() + second.size());
    bool has_spline = false;
    for (auto ids : {first, second}) {
      for (Id id : ids) {
        if (!operand_faces.insert(id).second) {
          return std::nullopt;
        }
        const auto &face = *indices.faces.at(id);
        const auto &surface = *indices.surfaces.at(face.surface);
        if (surface.kind != SurfaceKind::Plane && surface.kind != SurfaceKind::BSpline &&
            !(rounded_solid && (surface.kind == SurfaceKind::Sphere ||
                                surface.kind == SurfaceKind::Ruled)))
          return {};
        has_spline |= surface.kind != SurfaceKind::Plane;
      }
    }
    if (!has_spline) {
      return std::nullopt;
    }
    ScopedParameterCurveProofs proofs;
    proofs.enable_parallel_spline_validation();
    std::string error;

    auto model = [&]() -> std::optional<Model> {
      const std::scoped_lock vendor_lock(smlib_context_mutex);
      const auto &context = *SmApiGetOrCreateContext();
      auto inputs = timed(BooleanStage::Preparation, [&] {
        const auto a = assemble_native_faces(source, first, true, &error);
        const auto b = assemble_native_faces(source, second, true, &error);
        if (!a || !b || a->shells.size() != 1 || b->shells.size() != 1) {
          return std::pair<std::unique_ptr<SmBrep>, std::unique_ptr<SmBrep>>{};
        }
        return std::pair{SolidInput{context, indices, search_domains, rounded_solid}.build(first),
                         SolidInput{context, indices, search_domains, rounded_solid}.build(second)};
      });
      if (!inputs.first || !inputs.second) {
        return std::nullopt;
      }
      SmBrep *result = timed(BooleanStage::AnalyticSolve, [&] {
        SmBrep *solved = nullptr;
        const auto op = operation == BooleanOperation::Union    ? SM_BO_UNION :
                        operation == BooleanOperation::Subtract ? SM_BO_DIFFERENCE :
                                                                  SM_BO_INTERSECTION;
        check(SmApiBooleanWithOptions(inputs.first.get(),
                                      inputs.second.get(),
                                      op,
                                      FALSE,
                                      FALSE,
                                      preserve_source_faces ? FALSE : TRUE,
                                      FALSE,
                                      FALSE,
                                      solved),
              "SMLib Boolean");
        inputs.second.release();
        if (solved != inputs.first.get() ||
            (!solved->IsManifoldSolid() && solved->GetNumFaces() != 0))
        {
          throw std::runtime_error("SMLib failed to produce a closed solid");
        }
        return solved;
      });
      if (result->GetNumFaces() == 0) {
        // The existing solver has explicit empty-set and coincidence rules.
        return std::nullopt;
      }
      r_closed_output = true;
      return timed(BooleanStage::Reconstruction, [&] {
        SmBrepData records;
        SmTArray<SmAttribute *> attributes;
        check(records.FromBrep(*result, attributes), "Read SMLib result");
        if (preserve_source_faces) {
          complete_spline_trims(*result, records, attributes);
        }
        return convert_result(records, source, indices, operand_faces, output.face_sources);
      });
    }();
    if (!model) {
      return std::nullopt;
    }
    const bool verified = timed(BooleanStage::OutputValidation, [&] {
      std::vector<Id> faces;
      for (const auto &face : model->faces)
        faces.push_back(face.id);
      return assemble_imported_solid(*model, faces, error).has_value();
    });
    if (!verified)
      throw std::runtime_error(error);
    diagnostics.result_face_count = model->faces.size();
    output.status = BooleanStatus::Success;
    output.model = std::move(*model);
    return output;
  }
  catch (const UnmatchedSplineSupport &error) {
    // Merging coincident cylindrical strips can extend and reparameterize the
    // support. Retry with the original charts and the same full trim checks.
    // The vendor lock and the first attempt's inputs have already unwound.
    if (!preserve_source_faces) {
      return smlib_boolean(source, first, second, operation, true, initial_diagnostics,
                           search_domains, rounded_solid, r_closed_output);
    }
    if (trace && trace[0] != '\0' && std::string_view(trace) != "0") {
      std::fprintf(stderr, "SMLib Boolean declined: %s\n", error.what());
    }
    return {};
  }
  catch (const std::exception &error) {
    if (trace && trace[0] != '\0' && std::string_view(trace) != "0") {
      std::fprintf(stderr, "SMLib Boolean declined: %s\n", error.what());
    }
    return {};
  }
}

std::optional<std::array<BooleanResult, 2>> try_smlib_split(const Model &source,
                                                           std::span<const Id> first,
                                                           std::span<const Id> second)
{
  return with_face_search_domains([&](FaceSearchDomains &search_domains) {
    return smlib_split(source, first, second, search_domains);
  });
}

std::optional<Model> try_smlib_section(const Model &source,
                                       std::span<const Id> first,
                                       std::span<const Id> second)
{
  return with_face_search_domains([&](FaceSearchDomains &search_domains) {
    return smlib_section(source, first, second, search_domains);
  });
}

static void combine_round_corner_patches(Model &model, std::vector<Id> &ids)
{
  const ModelIndex index(model);
  std::map<Id, std::vector<Id>> patches;
  for (Id id : ids) {
    const Face &face = *index.faces.at(id);
    if (index.surfaces.at(face.surface)->kind == SurfaceKind::Sphere) {
      patches[face.surface].push_back(id);
    }
  }
  std::unordered_set<Id> removed;
  for (const auto &entry : patches) {
    const std::vector<Id> &group = entry.second;
    if (group.size() < 2) {
      continue;
    }
    const Face &first = *index.faces.at(group.front());
    std::map<Id, Coedge> rim;
    std::unordered_set<Id> internal;
    for (Id id : group) {
      const Face &part = *index.faces.at(id);
      if (part.group || !part.holes.empty() || part.orientation != first.orientation) {
        throw std::runtime_error("Incompatible spherical patch layout");
      }
      for (const Coedge &use : part.outer) {
        if (use.parameter_curve || internal.contains(use.edge)) {
          throw std::runtime_error("Incompatible spherical patch trim");
        }
        const auto [other, inserted] = rim.emplace(use.edge, use);
        if (!inserted) {
          if (other->second.reversed == use.reversed) {
            throw std::runtime_error("Spherical seam has inconsistent orientations");
          }
          internal.insert(use.edge);
          rim.erase(other);
        }
      }
    }
    std::map<Id, Coedge> outgoing;
    for (const auto &[id, use] : rim) {
      const Edge &edge = *index.edges.at(id);
      if (!outgoing.emplace(edge.vertices[use.reversed ? 1 : 0], use).second) {
        throw std::runtime_error("Spherical patch boundary branches");
      }
    }
    if (outgoing.empty()) {
      throw std::runtime_error("Spherical patch has no outer boundary");
    }
    const Id start = outgoing.begin()->first;
    Id vertex = start;
    std::vector<Coedge> loop;
    do {
      const auto entry = outgoing.find(vertex);
      if (entry == outgoing.end()) {
        throw std::runtime_error("Spherical patch boundary is open");
      }
      const Coedge &use = entry->second;
      loop.push_back(use);
      vertex = index.edges.at(use.edge)->vertices[use.reversed ? 0 : 1];
      outgoing.erase(entry);
    } while (vertex != start);
    if (!outgoing.empty()) {
      throw std::runtime_error("Spherical patch has multiple boundaries");
    }
    auto target = std::ranges::find(model.faces, first.id, &Face::id);
    target->outer = std::move(loop);
    removed.insert(group.begin() + 1, group.end());
  }
  std::erase_if(ids, [&](Id id) { return removed.contains(id); });
  std::erase_if(model.faces, [&](const Face &face) { return removed.contains(face.id); });
}

std::optional<BooleanResult> try_smlib_boolean(const Model &source,
                                               std::span<const Id> first,
                                               std::span<const Id> second,
                                               BooleanOperation operation,
                                               bool preserve_source_faces,
                                               const BooleanDiagnostics &initial_diagnostics)
{
  const auto solve = [&](const Model &model,
                         std::span<const Id> targets,
                         std::span<const Id> cutters,
                         bool keep_faces,
                         bool rounded_solid) -> std::optional<BooleanResult> {
    bool closed_output = false;
    const auto attempt = [&](double tolerance) {
      return with_face_search_domains(
          [&](FaceSearchDomains &search_domains) {
            return smlib_boolean(model, targets, cutters, operation, keep_faces,
                                 initial_diagnostics, search_domains, rounded_solid, closed_output);
          },
          tolerance);
    };
    if (auto result = attempt(smlib_transfer_tolerance)) {
      return result;
    }
    if (closed_output) {
      // A closed vendor result can still miss the stricter curve-to-face proof.
      // Refit the cuts with a tighter solver tolerance and unchanged publication checks.
      for (const double factor : {0.4, 0.3}) {
        if (auto result = attempt(factor * smlib_transfer_tolerance)) {
          return result;
        }
      }
    }
    return {};
  };
  // Corner patches share an analytic sphere but have separate editor faces.
  // Keep them separate when the caller needs their material or UV ancestry.
  if (!preserve_source_faces &&
      std::ranges::any_of(source.surfaces, [](const Surface &surface) {
        return surface.kind == SurfaceKind::Sphere;
      }))
  {
    const auto try_rounded = [&]() -> std::optional<BooleanResult> {
      const ModelIndex index(source);
      const auto has_round_support = [&](std::span<const Id> faces) {
        bool sphere = false, strip = false;
        for (Id id : faces) {
          if (!index.faces.contains(id)) {
            return false;
          }
          const SurfaceKind kind = index.surfaces.at(index.faces.at(id)->surface)->kind;
          sphere |= kind == SurfaceKind::Sphere;
          strip |= kind == SurfaceKind::Ruled;
        }
        return sphere && strip;
      };
      if (!has_round_support(first) || !has_round_support(second)) {
        return {};
      }
      Model joined = source;
      std::vector<Id> a(first.begin(), first.end()), b(second.begin(), second.end());
      combine_round_corner_patches(joined, a);
      combine_round_corner_patches(joined, b);
      if (a.size() == first.size() || b.size() == second.size() || !validate_source(joined)) {
        return {};
      }
      // Keep the joined supports and regenerate missing trims before the
      // result enters the same closed-boundary validation as ordinary Booleans.
      return solve(joined, a, b, true, true);
    };
    try {
      if (auto rounded = try_rounded()) {
        return rounded;
      }
    }
    catch (const std::runtime_error &) {
      // Fall back to the ordinary input path with the unmodified operands.
    }
  }
  // A beveled cap can have rational ruled strips without any spherical
  // corners. Keep their original profile intervals in ruled_chart instead
  // of normalizing each strip independently of its shared boundary edges.
  if (std::ranges::any_of(source.surfaces, [](const Surface &surface) {
        return surface.kind == SurfaceKind::Ruled;
      }))
  {
    const ModelIndex index(source);
    bool has_strip = false;
    const auto compatible = [&](Id id) {
      const Face &face = *index.faces.at(id);
      const Surface &surface = *index.surfaces.at(face.surface);
      if (surface.kind == SurfaceKind::Plane || surface.kind == SurfaceKind::BSpline) {
        return true;
      }
      if (surface.kind != SurfaceKind::Ruled ||
          index.curves.at(surface.curve)->kind != CurveKind::RationalQuadratic ||
          index.curves.at(surface.other_curve)->kind != CurveKind::RationalQuadratic ||
          std::ranges::any_of(face.outer, [](const Coedge &use) { return bool(use.parameter_curve); }))
      {
        return false;
      }
      has_strip = true;
      return true;
    };
    if (std::ranges::all_of(first, compatible) && std::ranges::all_of(second, compatible) &&
        has_strip)
    {
      return solve(source, first, second, /*keep_faces=*/true, /*rounded_solid=*/true);
    }
  }
  return solve(source, first, second, preserve_source_faces, false);
}
}  // namespace blender::solid::detail
