/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_face_regions.hh"
#include "id_index.hh"
#include "exact_predicates.hh"
#include <cmath>
#include <limits>
#include <algorithm>
#include "face_groups.hh"
#include "boolean_selection_internal.hh"

#include <map>
#include <set>
#include <stdexcept>

namespace blender::solid {
std::optional<BooleanFaceSelection> detail::select_resolved_boolean_faces(
    const Model &source, std::span<const ClassifiedFaceRegion> regions,
    BooleanOperation operation,std::span<const SharedFaceDecision> shared,std::string *error) try
{
  if (regions.size() > 131072 || shared.size() > 131072-regions.size())
    throw std::runtime_error("Native face selection exceeds its region budget");
  if (operation != BooleanOperation::Union && operation != BooleanOperation::Subtract &&
      operation != BooleanOperation::Intersect)
    throw std::runtime_error("Invalid native face selection operation");
  std::string message;
  if (!validate_source(source,&message)) throw std::runtime_error(message);
  std::map<Id,const Face *> faces;
  for (const Face &f : source.faces) faces.emplace(f.id,&f);
  std::set<Id> used;
  struct Decision { const Face *face; bool keep, reverse; };
  std::vector<Decision> decisions;
  for (const auto &region : regions) {
    if (!faces.contains(region.face) || !used.insert(region.face).second)
      throw std::runtime_error("Native face selection has a missing or repeated candidate face");
    if (region.operand != BooleanOperand::First && region.operand != BooleanOperand::Second)
      throw std::runtime_error("Native face selection has invalid operand ownership");
    if (region.membership != FaceRegionMembership::Inside &&
        region.membership != FaceRegionMembership::Outside)
      throw std::runtime_error("Native face selection requires resolved noncoincident whole-region membership");
    const bool inside = region.membership == FaceRegionMembership::Inside;
    const bool second = region.operand == BooleanOperand::Second;
    const bool keep = operation == BooleanOperation::Union ? !inside :
                      operation == BooleanOperation::Intersect ? inside : second == inside;
    decisions.push_back({faces.at(region.face),keep,
                         keep && operation == BooleanOperation::Subtract && second});
  }
  for (const auto &region : shared) {
    if (!faces.contains(region.face) || !used.insert(region.face).second)
      throw std::runtime_error("Shared face selection has missing or repeated ownership");
    decisions.push_back({faces.at(region.face),region.keep,false});
  }
  BooleanFaceSelection result{source,{},{},{}};
  result.model.faces.clear();
  for (const auto &decision : decisions) {
    if (!decision.keep) { result.discarded.push_back(decision.face->id); continue; }
    Face copy = *decision.face;
    if (decision.reverse) {
      copy.orientation = -copy.orientation;
      result.reversed.push_back(copy.id);
    }
    result.kept.push_back(copy.id);
    result.model.faces.push_back(std::move(copy));
  }
  detail::rebase_face_groups(result.model);
  if (!validate_source(result.model,&message)) throw std::runtime_error(message);
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
std::optional<BooleanFaceSelection> select_boolean_face_regions(
    const Model &source,std::span<const ClassifiedFaceRegion> regions,
    BooleanOperation operation,std::string *error)
{
  return detail::select_resolved_boolean_faces(source,regions,operation,{},error);
}
namespace {
struct PlaneInterval {
  long double lo, hi;
  PlaneInterval(long double x = 0) : lo(x), hi(x) {}
  PlaneInterval(long double a, long double b) : lo(a), hi(b) {}
};
PlaneInterval enclose(long double a, long double b)
{
  if (!std::isfinite(a) || !std::isfinite(b))
    throw std::runtime_error("Planar classification interval exceeded its range");
  const auto inf = std::numeric_limits<long double>::infinity();
  return {std::nextafter(a,-inf),std::nextafter(b,inf)};
}
PlaneInterval operator+(PlaneInterval a, PlaneInterval b) { return enclose(a.lo+b.lo,a.hi+b.hi); }
PlaneInterval operator-(PlaneInterval a, PlaneInterval b) { return enclose(a.lo-b.hi,a.hi-b.lo); }
PlaneInterval operator*(PlaneInterval a, PlaneInterval b)
{
  const std::array<long double,4> products{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
  for (auto value : products) if (!std::isfinite(value))
    throw std::runtime_error("Planar classification product exceeded its range");
  return enclose(*std::min_element(products.begin(),products.end()),
                 *std::max_element(products.begin(),products.end()));
}
bool plane_excludes_box(const Surface &s, const SurfaceBounds &box, double tolerance)
{
  PlaneInterval value, normal_bound;
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3, k = (i+2)%3;
    const auto n = PlaneInterval(s.u[j])*PlaneInterval(s.v[k])-
                   PlaneInterval(s.u[k])*PlaneInterval(s.v[j]);
    value = value+n*(PlaneInterval(box.min[i],box.max[i])-PlaneInterval(s.origin[i]));
    normal_bound = normal_bound+PlaneInterval(std::max(std::abs(n.lo),std::abs(n.hi)));
  }
  // L1 norm bounds the Euclidean normal length from above, conservatively.
  const auto band = normal_bound*PlaneInterval(tolerance);
  return value.lo > band.hi || value.hi < -band.hi;
}

bool boxes_separated(const SurfaceBounds &a, const SurfaceBounds &b, double tolerance)
{
  for (int i = 0; i < 3; ++i)
    if ((PlaneInterval(a.min[i])-PlaneInterval(b.max[i])).lo > tolerance ||
        (PlaneInterval(b.min[i])-PlaneInterval(a.max[i])).lo > tolerance) return true;
  return false;
}
}
std::optional<std::vector<ClassifiedFaceRegion>> classify_separated_planar_regions(
    const Model &source, std::span<const Id> candidates, std::span<const Id> opposite,
    BooleanOperand operand, PlanarRegionClassificationOptions options, std::string *error) try
{
  const auto &t = options.tolerance;
  if (opposite.empty() || candidates.size() > 4096 || opposite.size() > 4096 ||
      !std::isfinite(t.distance) || t.distance <= 0 || !std::isfinite(t.angle) ||
      t.angle < 0 || t.angle >= 1 || !options.max_pairs || options.max_pairs > 1048576 ||
      candidates.size() > options.max_pairs/opposite.size() ||
      !options.max_region_visits || options.max_region_visits > 16777216 ||
      !options.max_halfspace_visits || options.max_halfspace_visits > 16777216 ||
      (operand != BooleanOperand::First && operand != BooleanOperand::Second))
    throw std::runtime_error("Invalid planar whole-region classification request or budget");
  std::string message;
  const auto closed = assemble_native_faces(source,opposite,true,&message);
  if (!closed) throw std::runtime_error("Planar opposite body is not closed: "+message);
  const IdIndex<Face> faces(source.faces);
  const IdIndex<Surface> surfaces(source.surfaces);
  const IdIndex<Edge> edges(source.edges);
  const IdIndex<Curve> curves(source.curves);
  std::set<Id> all;
  for (const auto group : {candidates,opposite}) {
    std::set<Id> unique;
    for (Id id : group) {
      if (!faces.contains(id) || !unique.insert(id).second)
        throw std::runtime_error("Missing or repeated planar classification face");
      if (surfaces.at(faces.at(id)->surface)->kind != SurfaceKind::Plane)
        throw std::runtime_error("Whole-region boundary exclusion currently requires planar faces");
      all.insert(id);
    }
  }
  if (all.size() > 4096) throw std::runtime_error("Planar classification exceeds its preparation budget");
  std::vector<Id> ordered(all.begin(),all.end());
  std::vector<std::vector<std::vector<Coedge>>> borders(ordered.size());
  std::vector<FaceRegionRequest> requests;
  std::map<Id,SurfaceBounds> bounds;
  size_t occurrences = 0;
  for (size_t i = 0; i < ordered.size(); ++i) {
    const Face &f = *faces.at(ordered[i]);
    auto count = [&](const auto &loop) {
      if (loop.size() > 1048576-occurrences)
        throw std::runtime_error("Planar classification exceeds its arc budget");
      occurrences += loop.size();
    };
    count(f.outer); for (const auto &hole : f.holes) count(hole);
    borders[i].push_back(f.outer);
    borders[i].insert(borders[i].end(),f.holes.begin(),f.holes.end());
    SurfaceBounds box{{INFINITY,INFINITY,INFINITY},{-INFINITY,-INFINITY,-INFINITY}};
    double padding = t.distance;
    for (const auto &loop : borders[i]) for (const auto &use : loop) {
      const Edge &e = *edges.at(use.edge);
      const auto bound = bound_curve(*curves.at(e.curve),e.start,e.end);
      if (!bound) throw std::runtime_error("Native boundary has no conservative classification bound");
      padding = std::max(padding,use.parameter_tolerance);
      for (int axis = 0; axis < 3; ++axis) {
        box.min[axis] = std::min(box.min[axis],bound->min[axis]);
        box.max[axis] = std::max(box.max[axis],bound->max[axis]);
      }
    }
    for (int axis = 0; axis < 3; ++axis) {
      box.min[axis] = std::nextafter(double((long double)box.min[axis]-padding),-INFINITY);
      box.max[axis] = std::nextafter(double((long double)box.max[axis]+padding),INFINITY);
      if (!std::isfinite(box.min[axis]) || !std::isfinite(box.max[axis]))
        throw std::runtime_error("Planar classification bound exceeded its range");
    }
    bounds.emplace(f.id,box);
    FaceRegionOptions region;
    region.orientation = f.orientation; region.tolerance = t.distance;
    region.max_visits = options.max_region_visits; region.generate_witnesses = true;
    requests.push_back({f.surface,borders[i],region,std::nullopt,true,f.id});
  }
  const auto prepared = build_planar_regions_batch(source,requests,&message);
  if (!prepared) throw std::runtime_error("Planar classification trim preparation: "+message);
  if (prepared->witnesses.size() != ordered.size())
    throw std::runtime_error("Planar classification requires one connected region per face");
  std::map<Id,Vec3> witnesses;
  for (size_t i = 0; i < ordered.size(); ++i) {
    if (prepared->offsets[i+1]-prepared->offsets[i] != 1)
      throw std::runtime_error("Planar classification face has disconnected material");
    const Vec3 position = prepared->witnesses[i].position;
    const auto &box = bounds.at(ordered[i]);
    for (int axis = 0; axis < 3; ++axis)
      if (!std::isfinite(position[axis]) || position[axis] < box.min[axis] || position[axis] > box.max[axis])
        throw std::runtime_error("Planar witness lies outside its conservative face bound");
    witnesses.emplace(ordered[i],position);
  }
  size_t halfspace_visits = 0;
  auto visit = [&]() {
    if (halfspace_visits == options.max_halfspace_visits)
      throw std::runtime_error("Planar classification exhausted its halfspace predicate budget");
    ++halfspace_visits;
  };
  auto sign = [&](const Surface &plane, const Curve &line, double parameter) {
    visit();
    return detail::exact::line_plane_sign(plane,line,parameter);
  };
  // The bounded planar material lies in its boundary's convex hull. Exact
  // coplanarity and a nonzero common endpoint sign exclude its OPEN interior
  // from the opposing plane, while permitting boundary edges on that plane.
  auto one_sided_interior = [&](Id id, const Surface &opposing) {
    const Face &f = *faces.at(id);
    const Surface &support = *surfaces.at(f.surface);
    int side = 0;
    auto loop_clear = [&](const auto &loop) {
      for (const auto &use : loop) {
        const Edge &e = *edges.at(use.edge);
        const Curve &c = *curves.at(e.curve);
        if (c.kind != CurveKind::Line) return false;
        for (double parameter : {e.start,e.end}) {
          const auto on_support = sign(support,c,parameter);
          if (!on_support || *on_support != 0) return false;
          const auto value = sign(opposing,c,parameter);
          if (!value || (side && *value && side != *value)) return false;
          if (*value) side = *value;
        }
      }
      return true;
    };
    if (!loop_clear(f.outer)) return false;
    for (const auto &hole : f.holes) if (!loop_clear(hole)) return false;
    return side != 0;
  };
  struct StraightFace {
    std::vector<Vec3> endpoints;
    std::vector<std::array<Vec3,2>> segments;
    std::vector<std::vector<Vec3>> holes;
  };
  std::map<Id,std::optional<StraightFace>> straight_faces;
  auto straight = [&](Id id) -> const std::optional<StraightFace> & {
    if (straight_faces.contains(id)) return straight_faces.at(id);
    StraightFace data;
    const Face &f = *faces.at(id);
    const Surface &support = *surfaces.at(f.surface);
    auto loop_points = [&](const auto &loop, std::vector<Vec3> &points) {
      std::vector<Vec3> ends;
      for (const auto &use : loop) {
        const Edge &e = *edges.at(use.edge);
        const Curve &c = *curves.at(e.curve);
        if (c.kind != CurveKind::Line) return false;
        std::array<Vec3,2> pair;
        int index = 0;
        for (double parameter : {use.reversed ? e.end : e.start,
                                 use.reversed ? e.start : e.end}) {
          const auto on_support = sign(support,c,parameter);
          if (!on_support || *on_support != 0) return false;
          const Vec3 point = evaluate(c,parameter);
          for (int axis = 0; axis < 3; ++axis) {
            visit();
            const auto exact = detail::exact::product_sum_sign(
                {{c.origin[axis]},{c.u[axis],parameter},{-point[axis]}});
            if (!exact || *exact != 0) return false;
          }
          pair[index++] = point;
        }
        points.push_back(pair[0]); ends.push_back(pair[1]);
        data.segments.push_back(pair);
      }
      for (size_t i = 0; i < points.size(); ++i)
        if (!(ends[i] == points[(i+1)%points.size()])) return false;
      data.endpoints.insert(data.endpoints.end(),points.begin(),points.end());
      return true;
    };
    std::vector<Vec3> outer;
    bool valid = loop_points(f.outer,outer);
    for (const auto &hole : f.holes) {
      if (!valid) break;
      data.holes.emplace_back(); valid = loop_points(hole,data.holes.back());
    }
    return straight_faces.emplace(id,valid ? std::optional<StraightFace>(std::move(data)) :
                                           std::nullopt).first->second;
  };
  auto contacts_within_hole = [&](Id id, Id other) {
    if (faces.at(id)->holes.empty()) return false;
    const auto &candidate = straight(id), &opposing = straight(other);
    if (!candidate || !opposing) return false;
    const Surface &support = *surfaces.at(faces.at(id)->surface);
    std::vector<Vec3> contacts;
    int side = 0;
    for (Vec3 point : opposing->endpoints) {
      Curve constant; constant.origin = point;
      const auto value = sign(support,constant,0);
      if (!value || (side && *value && side != *value)) return false;
      if (*value) side = *value; else contacts.push_back(point);
    }
    // A whole coplanar face requires coincidence resolution. For distinct
    // planes and a one-sided polygon, contact consists only of zero vertices
    // and boundary edges with two zero endpoints.
    if (!side || contacts.empty()) return false;
    int axis = -1;
    for (int i = 0; i < 3; ++i) {
      visit();
      const int j = (i+1)%3, k = (i+2)%3;
      const auto nonzero = detail::exact::product_sum_sign(
          {{support.u[j],support.v[k]},{-support.u[k],support.v[j]}});
      if (nonzero && *nonzero) { axis = i; break; }
    }
    if (axis < 0) return false;
    const int j = (axis+1)%3, k = (axis+2)%3;
    auto orientation = [&](Vec3 a, Vec3 b, Vec3 c) {
      visit();
      return detail::exact::product_sum_sign({{a[j],b[k]},{-a[k],b[j]},
          {b[j],c[k]},{-b[k],c[j]},{c[j],a[k]},{-c[k],a[j]}});
    };
    auto in_box = [&](Vec3 point, Vec3 a, Vec3 b) {
      return point[j] >= std::min(a[j],b[j]) && point[j] <= std::max(a[j],b[j]) &&
             point[k] >= std::min(a[k],b[k]) && point[k] <= std::max(a[k],b[k]);
    };
    auto contains_point = [&](const auto &hole, Vec3 point) {
      int winding = 0;
      for (size_t i = 0; i < hole.size(); ++i) {
        const Vec3 a = hole[i], b = hole[(i+1)%hole.size()];
        const auto value = orientation(a,b,point);
        if (!value) return false;
        if (!*value && in_box(point,a,b)) return true;
        if (a[k] <= point[k] && point[k] < b[k] && *value > 0) ++winding;
        if (b[k] <= point[k] && point[k] < a[k] && *value < 0) --winding;
      }
      return winding != 0;
    };
    for (Vec3 point : contacts) {
      bool covered = false;
      for (const auto &hole : candidate->holes)
        if (contains_point(hole,point)) { covered = true; break; }
      if (!covered) return false;
    }
    for (const auto &segment : opposing->segments) {
      bool on_plane = true;
      for (Vec3 point : segment) {
        Curve constant; constant.origin = point;
        const auto value = sign(support,constant,0);
        if (!value) return false;
        on_plane &= *value == 0;
      }
      if (!on_plane || segment[0] == segment[1]) continue;
      const Vec3 middle = segment[0]*.5+segment[1]*.5;
      for (int coordinate = 0; coordinate < 3; ++coordinate) {
        visit();
        const auto exact = detail::exact::product_sum_sign(
            {{2,middle[coordinate]},{-segment[0][coordinate]},{-segment[1][coordinate]}});
        if (!exact || *exact) return false;
      }
      bool covered = false;
      for (const auto &hole : candidate->holes) {
        if (!contains_point(hole,segment[0]) || !contains_point(hole,segment[1])) continue;
        bool clear = true;
        for (size_t i = 0; i < hole.size(); ++i) {
          const Vec3 a = hole[i], b = hole[(i+1)%hole.size()];
          const auto ab0 = orientation(a,b,segment[0]), ab1 = orientation(a,b,segment[1]);
          const auto sa = orientation(segment[0],segment[1],a);
          const auto sb = orientation(segment[0],segment[1],b);
          if (!ab0 || !ab1 || !sa || !sb ||
              (*ab0 * *ab1 < 0 && *sa * *sb < 0) ||
              (!*sa && in_box(a,segment[0],segment[1]) &&
               !(a == segment[0]) && !(a == segment[1]))) {
            clear = false; break;
          }
        }
        // Once every possible interior boundary crossing is excluded, one
        // exact interior parameter seeds the segment's uniform closed-hole state.
        // Boundary endpoints alone can bracket an entirely exterior segment.
        if (clear && contains_point(hole,middle)) { covered = true; break; }
      }
      if (!covered) return false;
    }
    return true;
  };
  std::vector<ClassifiedFaceRegion> result;
  std::vector<Vec3> points;
  std::vector<size_t> resolved;
  for (Id id : candidates) {
    bool clear = true;
    for (Id other : opposite) {
      if (!boxes_separated(bounds.at(id),bounds.at(other),t.distance) &&
          !plane_excludes_box(*surfaces.at(faces.at(id)->surface),bounds.at(other),t.distance) &&
          !plane_excludes_box(*surfaces.at(faces.at(other)->surface),bounds.at(id),t.distance) &&
          !(options.allow_boundary_contact &&
            (one_sided_interior(id,*surfaces.at(faces.at(other)->surface)) ||
             contacts_within_hole(id,other)))) {
        clear = false; break;
      }
    }
    result.push_back({id,operand,FaceRegionMembership::Unresolved});
    if (clear) {
      resolved.push_back(result.size()-1); points.push_back(witnesses.at(id));
    }
  }
  const auto states = classify_body_points(source,std::vector<Id>(opposite.begin(),opposite.end()),
                                          points,t,&message);
  if (!states) throw std::runtime_error("Planar classification seed query: "+message);
  for (size_t i = 0; i < states->size(); ++i) {
    if ((*states)[i] == PointClassification::Inside) result[resolved[i]].membership = FaceRegionMembership::Inside;
    if ((*states)[i] == PointClassification::Outside) result[resolved[i]].membership = FaceRegionMembership::Outside;
  }
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
std::optional<NativeFaceAssembly> boolean_planar_face_groups(
    const Model &source, std::span<const Id> first, std::span<const Id> second,
    BooleanOperation operation, PlanarBooleanOptions options, std::string *error) try
{
  if (operation != BooleanOperation::Union && operation != BooleanOperation::Subtract &&
      operation != BooleanOperation::Intersect)
    throw std::runtime_error("Invalid planar Boolean operation");
  if (options.classification.tolerance.distance != options.partition.discovery.tolerance.distance)
    throw std::runtime_error("Planar Boolean classification and partition tolerances must match");
  options.partition.require_closed_operands = true;
  options.classification.allow_boundary_contact = true;
  std::string message;
  const auto partition = split_planar_face_groups(source,first,second,options.partition,&message);
  if (!partition) throw std::runtime_error("Planar Boolean partition: "+message);
  std::array<std::vector<Id>,2> faces;
  for (size_t i = 0; i < 2; ++i)
    for (const auto &piece : partition->operands[i]) faces[i].push_back(piece.face);
  std::vector<ClassifiedFaceRegion> classified;
  for (size_t i = 0; i < 2; ++i) {
    const auto states = classify_separated_planar_regions(partition->regions.model,faces[i],faces[1-i],
        i == 0 ? BooleanOperand::First : BooleanOperand::Second,options.classification,&message);
    if (!states) throw std::runtime_error("Planar Boolean classification: "+message);
    classified.insert(classified.end(),states->begin(),states->end());
  }
  const auto selected = select_boolean_face_regions(partition->regions.model,classified,operation,&message);
  if (!selected) throw std::runtime_error("Planar Boolean face selection: "+message);
  auto assembled = assemble_native_faces(selected->model,selected->kept,true,&message);
  if (!assembled) throw std::runtime_error("Planar Boolean assembly: "+message);
  std::map<Id, Id> sources;
  for (const auto &operand : partition->operands) {
    for (const OperandFacePiece &piece : operand) {
      sources.emplace(piece.face, piece.source);
    }
  }
  assembled->face_sources.reserve(assembled->model.faces.size());
  for (const Face &face : assembled->model.faces) {
    assembled->face_sources.push_back({face.id, sources.at(face.id)});
  }
  return assembled;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
}  // namespace blender::solid
