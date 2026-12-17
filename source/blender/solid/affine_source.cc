/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "affine_source_internal.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "id_index.hh"

#include <cmath>
#include <set>
#include <map>
#include <algorithm>
#include <limits>
#include <numeric>

namespace blender::solid {
namespace detail {
/** The largest absolute row sum of A^T A bounds the squared maximum stretch. */
double maximum_trim_stretch(const Affine &matrix)
{
  constexpr long double infinity = std::numeric_limits<long double>::infinity();
  long double squared = 1;
  for (const Vec3 &column : matrix.columns) {
    long double row = 0;
    for (const Vec3 &other : matrix.columns) {
      const auto gram = exact::product_sum(
          {{column.x, other.x}, {column.y, other.y}, {column.z, other.z}});
      if (!gram) {
        return std::numeric_limits<double>::infinity();
      }
      if (gram->back() == 0) {
        continue;
      }
      const long double sign = gram->back() > 0 ? 1 : -1;
      for (long double term : *gram) {
        row = std::nextafter(row + sign * term, infinity);
      }
    }
    squared = std::max(squared, row);
  }
  return squared > 1 ? std::nextafter(double(std::sqrt(squared)),
                                      std::numeric_limits<double>::infinity()) :
                       1;
}

template<typename Spline>
static void transform_poles(std::shared_ptr<const Spline> &spline, const auto &point)
{
  auto copy = std::make_shared<Spline>(*spline);
  for (Vec3 &pole : copy->poles) {
    pole = point(pole);
  }
  spline = std::move(copy);
}

static void transform_spatial_curve(Curve &curve, const auto &point, const auto &direction)
{
  if (curve.spline) {
    transform_poles(curve.spline, point);
    return;
  }
  curve.origin = point(curve.origin);
  if (curve.kind == CurveKind::RationalQuadratic) {
    curve.u = point(curve.u);
    curve.v = point(curve.v);
  }
  else {
    curve.u = direction(curve.u);
    curve.v = direction(curve.v);
    curve.w = direction(curve.w);
  }
}

static void transform_spatial_surface(Surface &surface, const auto &point, const auto &direction)
{
  if (surface.spline) {
    transform_poles(surface.spline, point);
    return;
  }
  surface.origin = point(surface.origin);
  surface.u = direction(surface.u);
  surface.v = direction(surface.v);
  surface.w = direction(surface.w);
  for (Vec3 &coefficient : surface.blend) {
    coefficient = direction(coefficient);
  }
}

static void transform_trimmed_face(Face &face, bool mirrored, double trim_stretch)
{
  if (mirrored) {
    face.orientation = -face.orientation;
  }
  if (trim_stretch > 1) {
    const auto scale = [&](std::vector<Coedge> &loop) {
      for (Coedge &use : loop) {
        if (use.parameter_curve) {
          use.parameter_tolerance *= trim_stretch;
        }
      }
    };
    scale(face.outer);
    for (auto &hole : face.holes) {
      scale(hole);
    }
  }
}

/* A full edit needs the exact flat history key as well as validation bounds.
 * Serialize while the proof is live, before the checked candidate is moved or
 * published. Stored references are still independently replayed and compared. */
static bool validate_transform(const Model &candidate,
                               std::vector<double> &bounds,
                               std::vector<uint8_t> *r_key,
                               size_t expected_bytes,
                               std::string *error)
{
  ScopedSourceValidation checked(candidate, bounds, error);
  if (!checked.valid()) {
    return false;
  }
  if (r_key && std::ranges::any_of(candidate.surfaces, [](const Surface &s) { return bool(s.spline); })) {
    *r_key = affine_history_key(candidate, expected_bytes);
  }
  return true;
}

static std::optional<EditResult> transform_source_components_impl(
    const Model &model,
    Selection selection,
    const Affine &matrix,
    std::string *error,
    const ValidatedModel *validated_source,
    std::vector<double> *r_bounds = nullptr,
    std::vector<uint8_t> *r_key = nullptr);

static std::optional<Model> transform_complete_impl(const Model &model,
                                                    const Affine &matrix,
                                                    std::string *error,
                                                    const ValidatedModel *source,
                                                    std::vector<double> *r_bounds = nullptr,
                                                    std::vector<uint8_t> *r_key = nullptr)
{
  const double determinant = dot(matrix.columns[0],cross(matrix.columns[1],matrix.columns[2]));
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if (!std::isfinite(determinant) || determinant == 0 || !finite(matrix.translation)) {
    if (error && error->empty()) *error = "A complete native transform needs finite invertible geometry";
    return {};
  }
  std::string legacy_error;
  const bool legacy = validate(model, &legacy_error);
  if (!legacy && !validate_source(model, error)) {
    if (error && error->empty()) *error = std::move(legacy_error);
    return {};
  }
  if (!legacy && matrix.columns == Affine{}.columns) {
    // Match the established translation path, including its treatment of unused supports.
    Selection all;
    all.vertices.reserve(model.vertices.size());
    for (const Vertex &vertex : model.vertices) {
      all.vertices.push_back(vertex.id);
    }
    auto moved = transform_source_components_impl(
        model, std::move(all), matrix, error, source, r_bounds, r_key);
    return moved ? std::optional(std::move(moved->model)) : std::nullopt;
  }
  auto direction = [&](Vec3 p) {
    return matrix.columns[0]*p.x+matrix.columns[1]*p.y+matrix.columns[2]*p.z;
  };
  auto point = [&](Vec3 p) { return direction(p)+matrix.translation; };
  Model result = model; result.affine_source.reset();
  for (auto &v : result.vertices) v.position = point(v.position);
  for (auto &c : result.curves) {
    transform_spatial_curve(c, point, direction);
  }
  std::set<Id> used;
  const double trim_stretch = legacy ? 1 : maximum_trim_stretch(matrix);
  if (!std::isfinite(trim_stretch)) {
    if (error) *error = "Could not bound spline trim correspondence after the transform";
    return {};
  }
  for (auto &f : result.faces) {
    used.insert(f.surface);
    transform_trimmed_face(f, determinant < 0, trim_stretch);
  }
  for (auto &s : result.surfaces) if (used.contains(s.id)) {
    transform_spatial_surface(s, point, direction);
  }
  ScopedParameterCurveProofs proofs;
  if (source) {
    proofs.reuse_transformed_spline_trims(*source, result, matrix);
  }
  // Spatial poles follow the affine map. UV trims, knots, and weights retain their chart.
  if (legacy && !validate(result, error)) {
    return {};
  }
  if (r_bounds ? !validate_transform(result,
                                     *r_bounds,
                                     r_key,
                                     model.affine_source ? model.affine_source->original.size() : 0,
                                     error) :
                 (!legacy && !validate_source(result, error)))
  {
    return {};
  }
  return result;
}
std::optional<Model> transform_complete_geometry(const Model &model, const Affine &matrix,
                                                 std::string *error)
{
  return transform_complete_impl(model, matrix, error, nullptr);
}
}  // namespace detail
namespace {
size_t affine_replay_work(const Model &model)
{
  size_t records = model.vertices.size() + model.curves.size() + model.surfaces.size() +
                   model.edges.size() + model.faces.size();
  const auto charge_curve = [&](const Curve &curve) {
    if (curve.spline) {
      records += curve.spline->poles.size() + curve.spline->knots.size();
    }
  };
  for (const Curve &curve : model.curves) {
    charge_curve(curve);
  }
  for (const Surface &surface : model.surfaces) {
    if (surface.spline) {
      records += surface.spline->poles.size() + surface.spline->u_knots.size() +
                 surface.spline->v_knots.size();
    }
  }
  const auto charge_loop = [&](const std::vector<Coedge> &loop) {
    records += loop.size();
    for (const Coedge &use : loop) {
      if (use.parameter_curve) {
        charge_curve(*use.parameter_curve);
      }
    }
  };
  for (const Face &face : model.faces) {
    charge_loop(face.outer);
    for (const auto &hole : face.holes) {
      charge_loop(hole);
    }
  }
  return records;
}

std::optional<AffineSourceFrame> recover(const Model &current,const AffineSource &reference)
{
  using namespace detail;
  if (reference.original.size() < 16 || reference.original.size() > max_affine_source_bytes ||
      reference.transforms.empty() || reference.transforms.size() > max_affine_steps) return {};
  // The original is a flat source, never another reference. Bound recursion
  // BEFORE decode, including deliberately nested or malformed stored records.
  uint64_t version = 0;
  for (int i = 0; i < 8; ++i) version |= uint64_t(reference.original[8+i]) << (8*i);
  if (version > 9 && version != 11) return {};
  // Replay every step and compare the full serialized geometry. Retain each
  // validated step so unchanged trim charts can use bounded affine transport.
  ScopedParameterCurveProofs proofs;
  Selection selection;
  const auto decoded = ValidatedModel::decode(
      reference.original.data(), reference.original.size(), selection);
  if (!decoded || decoded->model().affine_source ||
      affine_replay_work(decoded->model()) > max_affine_work / reference.transforms.size())
  {
    return {};
  }
  auto projected = decoded;
  for (const auto &matrix : reference.transforms) {
    auto next = transform_complete_impl(projected->model(), matrix, nullptr, &*projected);
    if (!next) return {};
    projected = ValidatedModel::create(std::make_shared<const Model>(std::move(*next)));
    if (!projected) return {};
  }
  const auto expected = encode_flat_source(projected->model()), actual = encode_flat_source(current);
  if (expected.empty() || actual != expected) return {};
  return AffineSourceFrame{decoded->model(), reference.transforms};
}
}  // namespace
std::optional<AffineSourceFrame> recover_affine_source(const Model &current)
{
  if (!current.affine_source) return {};
  return recover(current,*current.affine_source);
}
namespace detail {
static std::optional<AffineSourceFrame> center_spline_operands(
    const Model &model,
    std::span<const Id> first,
    std::span<const Id> second,
    bool require_spline_cutter,
    bool *r_prefer_centered = nullptr)
{
  if (first.empty() || second.empty() ||
      std::ranges::none_of(model.surfaces,
                           [](const Surface &support) { return bool(support.spline); }) ||
      affine_replay_work(model) > max_affine_work)
  {
    return {};
  }
  const double inf = std::numeric_limits<double>::infinity();
  Vec3 low{inf, inf, inf}, high{-inf, -inf, -inf};
  const IdIndex<Face> faces(model.faces);
  const IdIndex<Surface> supports(model.surfaces);
  std::set<Id> visited_supports;
  const std::array operands{first, second};
  for (size_t operand = 0; operand < operands.size(); ++operand) {
    bool found_spline = false;
    for (Id id : operands[operand]) {
      if (!faces.contains(id) || !supports.contains(faces.at(id)->surface)) {
        return {};
      }
      const Surface *support = supports.at(faces.at(id)->surface);
      if (!support->spline) {
        continue;
      }
      found_spline = true;
      if (operand != 0 || !visited_supports.insert(support->id).second) {
        continue;
      }
      for (Vec3 pole : support->spline->poles) {
        if (!std::isfinite(pole.x) || !std::isfinite(pole.y) || !std::isfinite(pole.z)) {
          return {};
        }
        for (int axis = 0; axis < 3; ++axis) {
          low[axis] = std::min(low[axis], pole[axis]);
          high[axis] = std::max(high[axis], pole[axis]);
        }
      }
    }
    if (!found_spline && (operand == 0 || require_spline_cutter)) {
      return {};
    }
  }
  if (low.x <= 0 && high.x >= 0 && low.y <= 0 && high.y >= 0 && low.z <= 0 && high.z >= 0) {
    return {};
  }
  const double diameter = std::max({high.x - low.x, high.y - low.y, high.z - low.z});
  if (!(diameter > 0 && std::isfinite(diameter))) {
    return {};
  }
  // A dyadic offset near the hull center avoids using the low-order bits
  // of an asymmetric control hull as the working origin.
  Affine placement;
  const int exponent = std::ilogb(diameter) - 4;
  for (int axis = 0; axis < 3; ++axis) {
    const double center = std::midpoint(low[axis], high[axis]);
    placement.translation[axis] = std::scalbn(std::round(std::scalbn(center, -exponent)),
                                              exponent);
    if (!std::isfinite(placement.translation[axis])) {
      return {};
    }
  }
  if (placement.translation == Vec3{}) {
    return {};
  }

  bool reversible = true;
  const auto local_point = [&](Vec3 point) {
    const Vec3 local = point - placement.translation;
    for (int axis = 0; reversible && axis < 3; ++axis) {
      reversible = std::isfinite(local[axis]) &&
                   exact::product_sum_sign(
                       {{local[axis]}, {placement.translation[axis]}, {-point[axis]}}) == 0;
    }
    return local;
  };
  const auto direction = [](Vec3 vector) { return vector; };
  Model local = model;
  local.affine_source.reset();
  for (Vertex &vertex : local.vertices) {
    vertex.position = local_point(vertex.position);
  }
  for (Curve &curve : local.curves) {
    transform_spatial_curve(curve, local_point, direction);
  }
  for (Surface &support : local.surfaces) {
    transform_spatial_surface(support, local_point, direction);
  }
  if (!reversible || !validate_source(model)) {
    return {};
  }
  if (r_prefer_centered) {
    const Vec3 offset = placement.translation;
    const double distance = std::max({std::abs(offset.x), std::abs(offset.y), std::abs(offset.z)});
    // For nearby bodies, keep the authored frame first so it can reuse the
    // roundoff bounds of previously fitted trims. Center distant bodies first.
    *r_prefer_centered = distance / diameter >= 8;
  }
  return AffineSourceFrame{std::move(local), {placement}};
}

std::optional<AffineSourceFrame> center_spline_boolean_operands(
    const Model &model, std::span<const Id> first, std::span<const Id> second,
    bool &r_prefer_centered)
{
  return center_spline_operands(model, first, second, true, &r_prefer_centered);
}

std::optional<AffineSourceFrame> center_spline_sheet_operands(
    const Model &model, std::span<const Id> target, std::span<const Id> cutter)
{
  return center_spline_operands(model, target, cutter, false);
}

std::shared_ptr<const AffineSource> restore_affine_source(
    const Model &current,std::vector<uint8_t> original,std::vector<Affine> transforms)
{
  auto reference = std::make_shared<AffineSource>();
  reference->original = std::move(original); reference->transforms = std::move(transforms);
  if (!recover(current,*reference)) return {};
  if (std::ranges::any_of(current.surfaces, [](const Surface &s) { return bool(s.spline); })) {
    reference->last_output = affine_history_key(current, reference->original.size());
  }
  return reference;
}
static void record_affine_source(const Model &before,
                                 Model &after,
                                 const Affine &matrix,
                                 std::vector<uint8_t> *key)
{
  after.affine_source.reset();
  if (before.vertices.empty()) return;
  auto reference = std::make_shared<AffineSource>();
  const auto &previous = before.affine_source;
  if (previous && previous->transforms.size() < max_affine_steps &&
      !previous->last_output.empty() &&
      previous->last_output == affine_history_key(before, previous->last_output.size()))
  {
    reference->original = previous->original;
    reference->transforms = previous->transforms;
  }
  else {
    /* A full construction history starts a new flat source. Replaying the entire
     * old history here cannot affect that decision or any bytes of the new frame. */
    const auto frame = previous && previous->transforms.size() < max_affine_steps ?
                           recover_affine_source(before) :
                           std::nullopt;
    if (frame) {
      reference->original = previous->original;
      reference->transforms = frame->transforms;
    }
    else {
      reference->original = encode_flat_source(before);
    }
  }
  if (reference->original.empty() || reference->original.size() > max_affine_source_bytes) return;
  reference->transforms.push_back(matrix);
  if (std::ranges::any_of(after.surfaces, [](const Surface &s) { return bool(s.spline); })) {
    reference->last_output = key ? std::move(*key) :
                                   affine_history_key(after, reference->original.size());
  }
  // after was produced by the same complete-transform routine. Readers and
  // Boolean consumers independently replay this record before trusting it.
  after.affine_source = std::move(reference);
}

void remember_affine_source(const Model &before, Model &after, const Affine &matrix)
{
  record_affine_source(before, after, matrix, nullptr);
}
}  // namespace detail
std::optional<Model> apply_affine_source(const Model &local,std::span<const Affine> transforms,
                                        std::string *error)
{
  using namespace detail;
  if (transforms.empty() || transforms.size() > max_affine_steps) {
    if (error) *error = "Invalid common affine source sequence";
    return {};
  }
  if (affine_replay_work(local) > max_affine_work / transforms.size()) {
    if (error) *error = "Common affine result projection exceeded its work budget";
    return {};
  }
  Model result = local; result.affine_source.reset();
  for (const auto &matrix : transforms) {
    auto next = transform_complete_geometry(result,matrix,error);
    if (!next) return {};
    result = std::move(*next);
  }
  if (!result.vertices.empty()) {
    auto reference = std::make_shared<AffineSource>();
    reference->original = encode_flat_source(local);
    reference->transforms.assign(transforms.begin(),transforms.end());
    if (!reference->original.empty() && reference->original.size() <= max_affine_source_bytes)
      result.affine_source = std::move(reference);
  }
  return result;
}
namespace detail {
namespace {
std::optional<Vec3> pullback_translation(std::span<const Affine> transforms,
                                        Vec3 world,
                                        bool allow_rounded_candidate = false)
{
  auto verified = [&](Vec3 candidate) {
    for (int axis = 0; axis < 3; ++axis) if (!std::isfinite(candidate[axis])) return false;
    std::array<exact::Expansion,3> value;
    for (int axis = 0; axis < 3; ++axis) value[axis] = {candidate[axis]};
    for (const auto &matrix : transforms) {
      std::array<exact::Expansion,3> next;
      for (int row = 0; row < 3; ++row) for (int column = 0; column < 3; ++column)
        if (!exact::accumulate_scaled(next[row],value[column],matrix.columns[column][row])) return false;
      value = std::move(next);
    }
    for (int axis = 0; axis < 3; ++axis)
      if (!exact::add_exact(value[axis],-world[axis]) || value[axis].back()) return false;
    return true;
  };
  // Commuting translations need no inverse. Otherwise an inverse only proposes
  // a candidate; original ordered coefficients must prove A*local == world.
  if (verified(world)) return world;
  Affine linear;
  for (const auto &matrix : transforms) for (auto &column : linear.columns)
    column = matrix.columns[0]*column.x+matrix.columns[1]*column.y+matrix.columns[2]*column.z;
  const auto &a = linear.columns[0],&b = linear.columns[1],&c = linear.columns[2];
  const double determinant = dot(a,cross(b,c));
  if (!std::isfinite(determinant) || determinant == 0) return {};
  const Vec3 candidate{dot(world,cross(b,c))/determinant,
                       dot(world,cross(c,a))/determinant,
                       dot(world,cross(a,b))/determinant};
  if (allow_rounded_candidate && std::isfinite(candidate.x) && std::isfinite(candidate.y) &&
      std::isfinite(candidate.z))
  {
    return candidate;
  }
  return verified(candidate) ? std::optional(candidate) : std::nullopt;
}
struct ComponentScope {
  enum Use : unsigned { Moving = 1, Fixed = 2 };
  std::set<Id> vertices, edges, faces;
  std::map<Id, unsigned> curves, surfaces;

  static bool moves(const std::map<Id, unsigned> &uses, Id id)
  {
    const auto it = uses.find(id);
    return it != uses.end() && (it->second & Moving);
  }

  bool shares_supports() const
  {
    auto is_shared = [](const auto &entry) { return entry.second == (Moving | Fixed); };
    return std::any_of(curves.begin(), curves.end(), is_shared) ||
           std::any_of(surfaces.begin(), surfaces.end(), is_shared);
  }
};
std::optional<Vec3> pullback_point(std::span<const Affine> transforms,Vec3 world)
{
  Vec3 candidate = world;
  for (auto it = transforms.rbegin(); it != transforms.rend(); ++it) {
    const auto &a = it->columns[0],&b = it->columns[1],&c = it->columns[2];
    const double determinant = dot(a,cross(b,c));
    if (!std::isfinite(determinant) || determinant == 0) return {};
    const Vec3 shifted = candidate-it->translation;
    candidate = {dot(shifted,cross(b,c))/determinant,
                 dot(shifted,cross(c,a))/determinant,
                 dot(shifted,cross(a,b))/determinant};
  }
  std::array<exact::Expansion,3> value;
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(candidate[axis])) return {};
    value[axis] = {candidate[axis]};
  }
  for (const auto &matrix : transforms) {
    std::array<exact::Expansion,3> next;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column)
        if (!exact::accumulate_scaled(next[row],value[column],matrix.columns[column][row])) return {};
      if (!exact::add_exact(next[row],matrix.translation[row])) return {};
    }
    value = std::move(next);
  }
  for (int axis = 0; axis < 3; ++axis)
    if (!exact::add_exact(value[axis],-world[axis]) || value[axis].back()) return {};
  return candidate;
}
std::optional<ComponentScope> component_scope(const Model &model,const Selection &selection)
{
  ComponentScope result;
  result.vertices.insert(selection.vertices.begin(),selection.vertices.end());
  if (result.vertices.empty()) return {};
  const IdIndex<Edge> edges(model.edges);
  size_t work = 0;
  auto visit = [&]() { return ++work <= max_affine_work; };
  for (const auto &e : model.edges) {
    if (!visit()) return {};
    const bool a = result.vertices.contains(e.vertices[0]),b = result.vertices.contains(e.vertices[1]);
    if (a != b) return {};
    if (a) result.edges.insert(e.id);
    result.curves[e.curve] |= a ? ComponentScope::Moving : ComponentScope::Fixed;
  }
  for (const auto &f : model.faces) {
    if (!visit()) return {};
    bool any = false,all = true;
    auto scan = [&](const auto &loop) {
      for (const auto &use : loop) {
        if (!visit()) return false;
        for (Id id : edges.at(use.edge)->vertices) {
          const bool selected = result.vertices.contains(id);
          any |= selected; all &= selected;
        }
      }
      return true;
    };
    if (!scan(f.outer)) return {};
    for (const auto &hole : f.holes) if (!scan(hole)) return {};
    if (any && !all) return {};
    if (all) result.faces.insert(f.id);
    result.surfaces[f.surface] |= all ? ComponentScope::Moving : ComponentScope::Fixed;
  }
  // Profiles may be geometric dependencies without a selected boundary edge.
  for (const auto &s : model.surfaces) {
    if (!visit()) return {};
    const auto it = result.surfaces.find(s.id);
    const unsigned state = it == result.surfaces.end() ? unsigned(ComponentScope::Fixed) :
                                                        it->second;
    if (s.kind == SurfaceKind::Extrusion || s.kind == SurfaceKind::Ruled || s.kind == SurfaceKind::Cone)
      result.curves[s.curve] |= state;
    if (s.kind == SurfaceKind::Ruled) result.curves[s.other_curve] |= state;
  }
  return result;
}
bool translated_point_agrees(Vec3 a,Vec3 b,Vec3 delta)
{
  for (int axis = 0; axis < 3; ++axis) {
    const double expected = a[axis]+delta[axis];
    if (!std::isfinite(expected) || !std::isfinite(b[axis])) return false;
    // No position-dependent floor: a small representable edit must not vanish.
    const long double allowance = 64*std::numeric_limits<double>::epsilon()*
                                  std::abs((long double)delta[axis]);
    if (std::abs((long double)b[axis]-expected) > allowance) return false;
  }
  return true;
}
bool translation_agrees(const Model &before,const Model &after,const ComponentScope &scope,Vec3 delta)
{
  auto point = [&](Vec3 a,Vec3 b,bool moving) {
    if (!moving) return a == b;
    return translated_point_agrees(a,b,delta);
  };
  const auto poles_agree = [&](const auto &a, const auto &b, bool moving) {
    if (!b || a->poles.size() != b->poles.size() || a->weights != b->weights) {
      return false;
    }
    for (size_t i = 0; i < a->poles.size(); ++i) {
      if (!point(a->poles[i], b->poles[i], moving)) {
        return false;
      }
    }
    return true;
  };
  for (size_t i = 0; i < before.vertices.size(); ++i)
    if (!point(before.vertices[i].position,after.vertices[i].position,
               scope.vertices.contains(before.vertices[i].id))) return false;
  for (size_t i = 0; i < before.curves.size(); ++i) {
    const Curve &a = before.curves[i],&b = after.curves[i];
    const bool moving = scope.moves(scope.curves, a.id);
    if (a.spline) {
      if (!poles_agree(a.spline, b.spline, moving) || a.origin != b.origin || a.u != b.u ||
          a.v != b.v || a.w != b.w || a.spline->degree != b.spline->degree ||
          a.spline->knots != b.spline->knots)
      {
        return false;
      }
      continue;
    }
    if (!point(a.origin,b.origin,moving) || a.w != b.w) return false;
    if (a.kind == CurveKind::RationalQuadratic) {
      if (!point(a.u,b.u,moving) || !point(a.v,b.v,moving)) return false;
    }
    else if (a.u != b.u || a.v != b.v) return false;
  }
  for (size_t i = 0; i < before.surfaces.size(); ++i) {
    const Surface &a = before.surfaces[i],&b = after.surfaces[i];
    const bool moving = scope.moves(scope.surfaces, a.id);
    if (a.spline && (!poles_agree(a.spline, b.spline, moving) ||
                     a.spline->u_degree != b.spline->u_degree ||
                     a.spline->v_degree != b.spline->v_degree ||
                     a.spline->u_count != b.spline->u_count ||
                     a.spline->v_count != b.spline->v_count ||
                     a.spline->u_knots != b.spline->u_knots || a.spline->v_knots != b.spline->v_knots))
    {
      return false;
    }
    if (!point(a.origin,b.origin,moving && !a.spline) ||
        a.u != b.u || a.v != b.v || a.w != b.w || a.blend != b.blend) return false;
  }
  return true;
}
}  // namespace
std::optional<EditResult> translate_affine_components(
    const Model &model,const Selection &normalized,Vec3 world_delta)
{
  const auto frame = recover_affine_source(model);
  if (!frame) return {};
  const auto scope = component_scope(frame->model,normalized);
  if (!scope || scope->shares_supports()) return {};
  const bool legacy = validate(frame->model);
  // An inverse may fall between doubles. For spline components the local
  // move remains a proposal until every replayed point and pole agrees with
  // the requested world edit below.
  const auto local_delta = pullback_translation(frame->transforms, world_delta, !legacy);
  if (!local_delta) return {};
  Model local = frame->model;
  std::string error;
  if (!legacy) {
    auto translated = translate_source_components(local, normalized, *local_delta, &error);
    if (!translated) {
      return {};
    }
    local = std::move(translated->model);
  }
  else {
    for (Vertex &vertex : local.vertices) {
      if (scope->vertices.contains(vertex.id)) {
        vertex.position = vertex.position + *local_delta;
      }
    }
    for (Curve &curve : local.curves) {
      if (scope->moves(scope->curves, curve.id)) {
        curve.origin = curve.origin + *local_delta;
        if (curve.kind == CurveKind::RationalQuadratic) {
          curve.u = curve.u + *local_delta;
          curve.v = curve.v + *local_delta;
        }
      }
    }
    for (Surface &surface : local.surfaces) {
      if (scope->moves(scope->surfaces, surface.id)) {
        surface.origin = surface.origin + *local_delta;
      }
    }
  }
  auto mapped = apply_affine_source(local,frame->transforms,&error);
  if (!mapped || !translation_agrees(model,*mapped,*scope,world_delta)) return {};
  return EditResult{std::move(*mapped),normalized};
}

static std::optional<EditResult> transform_source_components_impl(
    const Model &model,
    Selection selection,
    const Affine &matrix,
    std::string *error,
    const ValidatedModel *validated_source,
    std::vector<double> *r_bounds,
    std::vector<uint8_t> *r_key)
{
  const auto scope = component_scope(model, selection);
  if (!scope) {
    if (error) *error = "Transforming stored spline geometry requires complete connected pieces";
    return {};
  }
  const bool translation = matrix.columns == Affine{}.columns;
  const double determinant = dot(matrix.columns[0], cross(matrix.columns[1], matrix.columns[2]));
  const double trim_stretch = translation ? 1 : maximum_trim_stretch(matrix);
  if (!std::isfinite(determinant) || determinant == 0 || !std::isfinite(trim_stretch) ||
      !std::isfinite(matrix.translation.x) || !std::isfinite(matrix.translation.y) ||
      !std::isfinite(matrix.translation.z))
  {
    if (error) *error = "A native component transform needs a finite invertible matrix";
    return {};
  }
  const auto shared = [](const auto &entry) {
    return entry.second == (ComponentScope::Moving | ComponentScope::Fixed);
  };
  const size_t copies = std::ranges::count_if(scope->curves, shared) +
                        std::ranges::count_if(scope->surfaces, shared);
  if (copies > std::numeric_limits<Id>::max() - model.next_id) {
    if (error) *error = "A native component transform exhausted support identities";
    return {};
  }
  const auto direction = [&](Vec3 p) {
    return translation ? p :
                         matrix.columns[0] * p.x + matrix.columns[1] * p.y +
                             matrix.columns[2] * p.z;
  };
  const auto point = [&](Vec3 p) { return direction(p) + matrix.translation; };
  EditResult result{model, std::move(selection)};
  Model &moved = result.model;
  moved.affine_source.reset();
  for (Vertex &v : moved.vertices) {
    if (scope->vertices.contains(v.id)) v.position = point(v.position);
  }

  /* Keep topology and trim charts intact. Only the moving uses of shared spatial
   * support change reference, so the other component retains the original geometry. */
  auto move_supports = [&](const auto &originals, auto &supports, const auto &uses, auto move) {
    std::map<Id, Id> copies;
    for (size_t i = 0; i < originals.size(); ++i) {
      const auto &source = originals[i];
      if (!scope->moves(uses, source.id)) continue;
      auto transformed = source;
      move(transformed);
      if (uses.at(source.id) & ComponentScope::Fixed) {
        transformed.id = moved.next_id++;
        copies.emplace(source.id, transformed.id);
        supports.push_back(std::move(transformed));
      }
      else {
        supports[i] = std::move(transformed);
      }
    }
    return copies;
  };
  const auto curves = move_supports(model.curves, moved.curves, scope->curves, [&](Curve &curve) {
    transform_spatial_curve(curve, point, direction);
  });
  auto retarget = [](const auto &copies, Id &id) {
    if (const auto it = copies.find(id); it != copies.end()) id = it->second;
  };
  const auto surfaces =
      move_supports(model.surfaces, moved.surfaces, scope->surfaces, [&](Surface &surface) {
        transform_spatial_surface(surface, point, direction);
        if (!surface.spline) {
          retarget(curves, surface.curve);
          retarget(curves, surface.other_curve);
        }
      });
  for (Edge &edge : moved.edges) {
    if (scope->edges.contains(edge.id)) retarget(curves, edge.curve);
  }
  for (Face &face : moved.faces) {
    if (scope->faces.contains(face.id)) {
      retarget(surfaces, face.surface);
      transform_trimmed_face(face, determinant < 0, trim_stretch);
    }
  }
  ScopedParameterCurveProofs proofs;
  if (validated_source) {
    proofs.reuse_transformed_spline_trims(*validated_source, moved, matrix);
  }
  if (r_bounds ? !validate_transform(moved,
                                     *r_bounds,
                                     r_key,
                                     model.affine_source ? model.affine_source->original.size() : 0,
                                     error) :
                 !validate_source(moved, error))
  {
    return {};
  }
  return result;
}

std::optional<EditResult> transform_source_components(const Model &model,
                                                      Selection selection,
                                                      const Affine &matrix,
                                                      std::string *error)
{
  return transform_source_components_impl(model, std::move(selection), matrix, error, nullptr);
}

std::optional<EditResult> translate_source_components(const Model &model,
                                                      Selection selection,
                                                      Vec3 delta,
                                                      std::string *error)
{
  Affine matrix;
  matrix.translation = delta;
  return transform_source_components(model, std::move(selection), matrix, error);
}

std::optional<EditResult> extrude_affine_elements(
    const Model &model,const Selection &normalized,Vec3 offset)
{
  // Face-region extrusion changes existing topology and has a separate contract.
  if (normalized.mode == 4 && !normalized.faces.empty()) return {};
  const auto frame = recover_affine_source(model);
  if (!frame) return {};
  const auto local_offset = pullback_translation(frame->transforms,offset);
  if (!local_offset) return {};
  std::string error;
  auto local = extrude_elements(frame->model,normalized,*local_offset,&error);
  if (!local) return {};
  auto mapped = apply_affine_source(local->model,frame->transforms,&error);
  if (!mapped || !mapped->affine_source ||
      mapped->vertices.size() != model.vertices.size()+normalized.vertices.size()) return {};

  // Adding faces can make a formerly unused support participate in projection.
  // Prove that every pre-existing record is still byte-for-byte unchanged.
  Model prefix = *mapped;
  prefix.vertices.resize(model.vertices.size());
  prefix.curves.resize(model.curves.size());
  prefix.edges.resize(model.edges.size());
  prefix.surfaces.resize(model.surfaces.size());
  prefix.faces.resize(model.faces.size()); prefix.next_id = model.next_id;
  if (encode_flat_source(prefix) != encode_flat_source(model)) return {};

  for (size_t i = 0; i < normalized.vertices.size(); ++i) {
    const auto *original = vertex(model,normalized.vertices[i]);
    if (!original || !translated_point_agrees(original->position,
        mapped->vertices[model.vertices.size()+i].position,offset)) return {};
    // Each new rail uses this requested direction. Exact pullback verification
    // alone does not guarantee that floating-point replay stores that direction.
    const auto &rail = mapped->curves[model.curves.size()+i];
    if (rail.kind != CurveKind::Line || rail.origin != original->position || rail.u != offset)
      return {};
  }
  // Shifted boundary supports must follow the requested current-space motion,
  // including the point-valued controls of rational quadratics.
  std::set<Id> checked;
  size_t shifted = model.curves.size()+normalized.vertices.size();
  for (Id id : normalized.edges) {
    const auto *boundary = edge(model,id);
    if (!boundary) return {};
    if (!checked.insert(boundary->curve).second) continue;
    const Curve &a = *curve(model,boundary->curve),&b = mapped->curves[shifted++];
    if (!translated_point_agrees(a.origin,b.origin,offset) || a.w != b.w) return {};
    if (a.kind == CurveKind::RationalQuadratic) {
      if (!translated_point_agrees(a.u,b.u,offset) || !translated_point_agrees(a.v,b.v,offset))
        return {};
    }
    else if (a.u != b.u || a.v != b.v) return {};
  }
  return EditResult{std::move(*mapped),std::move(local->selection)};
}
void remember_affine_face_extrusion(const Model &model,const Selection &normalized,
                                    Vec3 offset,EditResult &result)
{
  result.model.affine_source.reset();
  const auto frame = recover_affine_source(model);
  if (!frame) return;
  const auto local_offset = pullback_translation(frame->transforms,offset);
  if (!local_offset) return;
  std::string error;
  // The decoded authored model is flat, so this cannot recurse through another
  // optional reference. The ordinary edit has already succeeded independently.
  auto local = extrude_elements(frame->model,normalized,*local_offset,&error);
  if (!local) return;
  remember_replayed_extrusion(*frame, model.next_id, std::move(*local), result);
}

std::optional<Vec3> pullback_affine_vector(std::span<const Affine> transforms, Vec3 vector)
{
  return pullback_translation(transforms, vector);
}

void remember_affine_profile_fill(const Model &source, Profile &profile)
{
  profile.model.affine_source.reset();
  auto frame = recover_affine_source(source);
  if (!frame) {
    return;
  }

  // Profile preparation appends one plane and one face. Pull back the plane's
  // actual basis because a new basis built locally could parameterize it differently.
  Surface support = profile.model.surfaces.back();
  Face cap = profile.model.faces.back();
  const auto origin = pullback_point(frame->transforms, support.origin);
  const auto u = pullback_translation(frame->transforms, support.u);
  const auto v = pullback_translation(frame->transforms, support.v);
  if (!origin || !u || !v) {
    return;
  }
  support.origin = *origin;
  support.u = *u;
  support.v = *v;
  for (const Affine &matrix : frame->transforms) {
    if (dot(matrix.columns[0], cross(matrix.columns[1], matrix.columns[2])) < 0) {
      cap.orientation = -cap.orientation;
    }
  }
  Model local = std::move(frame->model);
  local.surfaces.push_back(std::move(support));
  local.faces.push_back(std::move(cap));
  local.next_id = profile.model.next_id;
  const auto mapped = apply_affine_source(local, frame->transforms);
  if (!mapped || !mapped->affine_source) {
    return;
  }
  const auto expected = encode_flat_source(*mapped);
  if (!expected.empty() && expected == encode_flat_source(profile.model)) {
    profile.model.affine_source = mapped->affine_source;
  }
}

void remember_replayed_extrusion(const AffineSourceFrame &frame,
                                 Id first_new_id,
                                 EditResult local,
                                 EditResult &result)
{
  // Extrusion evaluates profile(t) + u*v: its origin is not part of the
  // surface equation. Only adjust this unused field on NEW authored supports,
  // never source data or a geometric coefficient. Original ordered matrices
  // must prove the pullback, and full floating-point replay must still match.
  const IdIndex<Surface> expected_surfaces(result.model.surfaces);
  if (local.model.surfaces.size() > max_affine_work/frame.transforms.size()) return;
  for (auto &support : local.model.surfaces) {
    if (support.id < first_new_id || support.kind != SurfaceKind::Extrusion) continue;
    if (!expected_surfaces.contains(support.id)) return;
    const auto *expected = expected_surfaces.at(support.id);
    if (!expected || expected->kind != SurfaceKind::Extrusion) return;
    const auto origin = pullback_point(frame.transforms,expected->origin);
    if (!origin) return;
    support.origin = *origin;
  }
  auto mapped = apply_affine_source(local.model,frame.transforms);
  if (!mapped || !mapped->affine_source) return;
  // Full equality also protects topology changes, active IDs, face orientation,
  // shared supports and every untouched component. No near-geometry equivalence
  // is inferred if the two floating-point constructions differ.
  Model flat = *mapped; flat.affine_source.reset();
  const auto expected = encode(flat, local.selection);
  if (expected.empty() || expected != encode(result.model, result.selection)) return;
  result.model.affine_source = mapped->affine_source;
}
}  // namespace detail

static std::optional<EditResult> transform_checked_components(
    const ValidatedModel &source, Selection selection, const Affine &matrix,
    std::string *error, std::vector<double> *r_bounds)
{
  detail::ScopedSourceValidation validated(source);
  const Model &model = source.model();
  selection = normalize_selection(model, std::move(selection));
  const bool complete = selection.vertices.size() == model.vertices.size();
  detail::ScopedParameterCurveProofs proofs;
  proofs.reuse_verified_spline_trims(source);
  std::vector<uint8_t> key;
  auto *r_key = complete && r_bounds ? &key : nullptr;
  // A complete rotation also transforms unused curves, as required by replay.
  if (complete && matrix.columns != Affine{}.columns) {
    auto moved = detail::transform_complete_impl(model, matrix, error, &source, r_bounds, r_key);
    if (!moved) {
      return {};
    }
    detail::record_affine_source(model, *moved, matrix, r_key);
    return EditResult{std::move(*moved), std::move(selection)};
  }
  auto result = detail::transform_source_components_impl(
      model, std::move(selection), matrix, error, &source, r_bounds, r_key);
  if (result && complete) {
    detail::record_affine_source(model, result->model, matrix, r_key);
  }
  return result;
}

std::optional<EditResult> transform_validated_spline_components(
    const ValidatedModel &source, Selection selection, const Affine &matrix, std::string *error)
{
  return transform_checked_components(source, std::move(selection), matrix, error, nullptr);
}

std::optional<ValidatedModel> ValidatedModel::transform_spline_components(
    Selection &selection, const Affine &matrix, std::string *error) const
{
  std::vector<double> bounds;
  auto result = transform_checked_components(*this, selection, matrix, error, &bounds);
  if (!result) {
    return {};
  }
  /* Both transform paths check all source records and fill the bounds before returning.
   * Only optional affine history metadata is added between that check and this move. */
  ValidatedModel next(std::make_shared<const Model>(std::move(result->model)));
  if (!bounds.empty()) {
    next.spline_bounds_ = std::make_shared<const std::vector<double>>(std::move(bounds));
  }
  selection = std::move(result->selection);
  return next;
}

std::optional<EditResult> translate_validated_spline_components(
    const ValidatedModel &source, Selection selection, const Vec3 translation, std::string *error)
{
  const Model &model = source.model();
  selection = normalize_selection(model, std::move(selection));
  Affine matrix;
  matrix.translation = translation;
  detail::ScopedParameterCurveProofs proofs;
  proofs.reuse_verified_spline_trims(source);
  return detail::transform_source_components_impl(
      model, std::move(selection), matrix, error, &source);
}
bool preserve_append_source(const Model &before,Model &after)
{
  // Recover before clearing optional metadata, including for aliased callers.
  const auto frame = recover_affine_source(before);
  after.affine_source.reset();
  if (!frame || after.vertices.size() < before.vertices.size() ||
      after.curves.size() < before.curves.size() || after.edges.size() < before.edges.size() ||
      after.faces.size() != before.faces.size() || after.surfaces.size() != before.surfaces.size() ||
      after.next_id < before.next_id) return false;
  const size_t records = after.vertices.size()+after.curves.size()+after.edges.size()+
                         after.surfaces.size()+after.faces.size();
  if (records > detail::max_affine_work/frame->transforms.size() || !validate(after)) return false;
  Model prefix = after;
  prefix.vertices.resize(before.vertices.size()); prefix.curves.resize(before.curves.size());
  prefix.edges.resize(before.edges.size()); prefix.next_id = before.next_id;
  if (detail::encode_flat_source(prefix) != detail::encode_flat_source(before)) return false;

  Model local = frame->model;
  for (size_t i = before.vertices.size(); i < after.vertices.size(); ++i) {
    Vertex copy = after.vertices[i];
    if (copy.id < before.next_id) return false;
    const auto point = detail::pullback_point(frame->transforms,copy.position);
    if (!point) return false;
    copy.position = *point; local.vertices.push_back(copy);
  }
  for (size_t i = before.curves.size(); i < after.curves.size(); ++i) {
    Curve copy = after.curves[i];
    if (copy.id < before.next_id || copy.kind == CurveKind::BSpline) return false;
    const auto origin = detail::pullback_point(frame->transforms,copy.origin);
    const bool points = copy.kind == CurveKind::RationalQuadratic;
    const auto u = points ? detail::pullback_point(frame->transforms,copy.u) :
                            detail::pullback_translation(frame->transforms,copy.u);
    const auto v = points ? detail::pullback_point(frame->transforms,copy.v) :
                            detail::pullback_translation(frame->transforms,copy.v);
    const auto w = points ? std::optional(copy.w) :
                            detail::pullback_translation(frame->transforms,copy.w);
    if (!origin || !u || !v || !w) return false;
    copy.origin = *origin; copy.u = *u; copy.v = *v; copy.w = *w;
    local.curves.push_back(std::move(copy));
  }
  for (size_t i = before.edges.size(); i < after.edges.size(); ++i) {
    if (after.edges[i].id < before.next_id) return false;
    local.edges.push_back(after.edges[i]);
  }
  local.next_id = after.next_id;
  const auto projected = apply_affine_source(local,frame->transforms);
  if (!projected || !projected->affine_source ||
      detail::encode_flat_source(*projected) != detail::encode_flat_source(after)) return false;
  after.affine_source = projected->affine_source;
  return true;
}
}  // namespace blender::solid
