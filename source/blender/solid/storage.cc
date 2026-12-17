/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SOL_geometry.hh"
#include "SOL_parameter_curves.hh"
#include "SOL_spline.hh"
#include "affine_source_internal.hh"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace blender::solid {
namespace {
constexpr size_t max_records = 1 << 20;
constexpr size_t max_bytes = 128 << 20;
constexpr uint64_t magic = 0x3144494c4f534e41; /* ANSOLID1, little endian. */
uint64_t checksum(const uint8_t *data, size_t size)
{
  uint64_t value = 14695981039346656037ull;
  for (size_t i = 0; i < size; i++)
    value = (value ^ data[i]) * 1099511628211ull;
  return value;
}
struct Writer {
  std::vector<uint8_t> data;
  void integer(uint64_t value)
  {
    if (data.size() > max_bytes - 8)
      throw std::runtime_error("Analytic source byte budget exceeded");
    for (int i = 0; i < 8; i++)
      data.push_back(uint8_t(value >> (i * 8)));
  }
  void scalar(double value)
  {
    integer(std::bit_cast<uint64_t>(value));
  }
  void point(Vec3 v)
  {
    scalar(v.x);
    scalar(v.y);
    scalar(v.z);
  }
  template<typename T, typename Fn> void sequence(const std::vector<T> &items, Fn write)
  {
    if (items.size() > max_records)
      throw std::runtime_error("Analytic source record budget exceeded");
    integer(items.size());
    for (const auto &item : items)
      write(item);
  }
  void spline(const RationalBSplineCurve &s)
  {
    integer(uint64_t(s.degree));
    sequence(s.knots, [&](double t) { scalar(t); });
    sequence(s.poles, [&](Vec3 p) { point(p); });
    sequence(s.weights, [&](double w) { scalar(w); });
  }
  void spline(const RationalBSplineSurface &s)
  {
    integer(s.u_degree);
    integer(s.v_degree);
    integer(s.u_count);
    integer(s.v_count);
    sequence(s.u_knots, [&](double t) { scalar(t); });
    sequence(s.v_knots, [&](double t) { scalar(t); });
    sequence(s.poles, [&](Vec3 p) { point(p); });
    sequence(s.weights, [&](double w) { scalar(w); });
  }
  void parameter_curve(const Curve &c)
  {
    integer(uint64_t(c.kind));
    point(c.origin); point(c.u); point(c.v); point(c.w);
    if (c.kind == CurveKind::BSpline)
      spline(*c.spline);
  }
};
struct Reader {
  const uint8_t *data;
  size_t size, cursor = 0;
  uint64_t integer()
  {
    if (cursor > size || size - cursor < 8)
      throw std::runtime_error("Truncated analytic source");
    uint64_t value = 0;
    for (int i = 0; i < 8; i++)
      value |= uint64_t(data[cursor++]) << (i * 8);
    return value;
  }
  double scalar()
  {
    const double value = std::bit_cast<double>(integer());
    if (!std::isfinite(value))
      throw std::runtime_error("Nonfinite analytic source coordinate");
    return value;
  }
  Vec3 point()
  {
    const double x = scalar(), y = scalar(), z = scalar();
    return {x, y, z};
  }
  template<typename T, typename Fn> std::vector<T> sequence(Fn read)
  {
    const uint64_t count = integer();
    if (count > max_records || count > (size - cursor) / 8)
      throw std::runtime_error("Invalid analytic source record count");
    std::vector<T> items;
    items.reserve(size_t(count));
    for (uint64_t i = 0; i < count; i++)
      items.push_back(read());
    return items;
  }
  std::shared_ptr<const RationalBSplineCurve> spline()
  {
    auto s = std::make_shared<RationalBSplineCurve>();
    const auto degree = integer();
    if (degree == 0 || degree > 32)
      throw std::runtime_error("Invalid stored spline degree");
    s->degree = int(degree);
    s->knots = sequence<double>([&]() { return scalar(); });
    s->poles = sequence<Vec3>([&]() { return point(); });
    s->weights = sequence<double>([&]() { return scalar(); });
    return s;
  }
  std::shared_ptr<const RationalBSplineSurface> spline_surface()
  {
    auto s = std::make_shared<RationalBSplineSurface>();
    const auto u_degree = integer(), v_degree = integer();
    const auto u_count = integer(), v_count = integer();
    if (!u_degree || u_degree > 32 || !v_degree || v_degree > 32 ||
        !u_count || !v_count || u_count > max_records / v_count)
      throw std::runtime_error("Invalid stored spline surface dimensions");
    s->u_degree = int(u_degree);
    s->v_degree = int(v_degree);
    s->u_count = size_t(u_count);
    s->v_count = size_t(v_count);
    s->u_knots = sequence<double>([&]() { return scalar(); });
    s->v_knots = sequence<double>([&]() { return scalar(); });
    s->poles = sequence<Vec3>([&]() { return point(); });
    s->weights = sequence<double>([&]() { return scalar(); });
    return s;
  }
  std::shared_ptr<const Curve> parameter_curve()
  {
    auto c = std::make_shared<Curve>();
    const auto kind = integer();
    if (kind > uint64_t(CurveKind::BSpline))
      throw std::runtime_error("Unsupported parameter curve type");
    c->kind = CurveKind(kind);
    c->origin = point(); c->u = point(); c->v = point(); c->w = point();
    if (c->kind == CurveKind::BSpline)
      c->spline = spline();
    return c;
  }
};
}  // namespace

std::vector<uint8_t> encode(const Model &m, const Selection &input_selection) try
{
  detail::ScopedParameterCurveProofs proofs;
  if (!validate_source(m))
    return {};
  const Selection selection = normalize_selection(m, input_selection);
  const bool spline_surfaces = std::any_of(m.surfaces.begin(), m.surfaces.end(), [](const Surface &s) {
    return s.kind == SurfaceKind::BSpline;
  });
  // Construction references are optional. Keep flat source layouts unchanged,
  // and omit stale/oversized records rather than changing stored geometry.
  const auto frame = recover_affine_source(m);
  const bool framed = frame && m.affine_source->original.size()+
      2*detail::encode_flat_source(m).size()+frame->transforms.size()*96+128 < max_bytes;
  bool general = framed || spline_surfaces;
  for (const Curve &c : m.curves)
    general |= c.kind == CurveKind::BSpline;
  for (const Face &f : m.faces) {
    for (const Coedge &use : f.outer)
      general |= bool(use.parameter_curve);
    for (const auto &hole : f.holes)
      for (const Coedge &use : hole)
        general |= bool(use.parameter_curve);
  }
  Writer out;
  out.integer(magic);
  // Version 12 combines the full native source layout with a verified frame.
  // Keep earlier layouts for unframed data and frames over legacy geometry.
  const bool rich_frame = framed && (spline_surfaces || !validate(frame->model));
  out.integer(rich_frame ? 12 : spline_surfaces ? 11 : framed ? 10 : general ? 9 : 6);
  out.integer(m.next_id);
  out.sequence(m.vertices, [&](const Vertex &v) {
    out.integer(v.id);
    out.point(v.position);
  });
  out.sequence(m.curves, [&](const Curve &c) {
    out.integer(c.id);
    out.integer(uint64_t(c.kind));
    out.point(c.origin);
    out.point(c.u);
    out.point(c.v);
    out.point(c.w);
    if (c.kind == CurveKind::BSpline) {
      out.spline(*c.spline);
    }
  });
  out.sequence(m.edges, [&](const Edge &e) {
    out.integer(e.id);
    out.integer(e.curve);
    out.integer(e.vertices[0]);
    out.integer(e.vertices[1]);
    out.scalar(e.start);
    out.scalar(e.end);
  });
  out.sequence(m.surfaces, [&](const Surface &s) {
    out.integer(s.id);
    out.integer(uint64_t(s.kind));
    out.point(s.origin);
    out.point(s.u);
    out.point(s.v);
    out.integer(s.curve);
    out.scalar(s.start);
    out.scalar(s.end);
    out.point(s.w);
    for (Vec3 coefficient : s.blend)
      out.point(coefficient);
    out.scalar(s.blend_cot);
    out.scalar(s.blend_v_start);
    out.scalar(s.blend_v_end);
    out.integer(s.other_curve);
    out.integer(s.reverse_first);
    out.integer(s.reverse_second);
    if (s.kind == SurfaceKind::BSpline) {
      out.spline(*s.spline);
    }
  });
  auto coedge = [&](const Coedge &use) {
    out.integer(use.edge);
    out.integer(use.reversed);
    if (general)
      out.integer(bool(use.parameter_curve));
    if (general && use.parameter_curve) {
      out.scalar(use.parameter_tolerance);
      out.parameter_curve(*use.parameter_curve);
    }
  };
  out.sequence(m.faces, [&](const Face &f) {
    out.integer(f.id);
    out.integer(f.surface);
    out.integer(f.orientation > 0 ? 1 : 0);
    out.integer(f.group);
    out.sequence(f.outer, coedge);
    out.sequence(f.holes, [&](const std::vector<Coedge> &hole) { out.sequence(hole, coedge); });
  });
  auto id = [&](Id value) { out.integer(value); };
  out.sequence(selection.vertices, id);
  out.sequence(selection.edges, id);
  out.sequence(selection.faces, id);
  out.integer(selection.mode);
  out.integer(selection.active);
  if (framed) {
    const auto &reference = *m.affine_source;
    out.integer(reference.original.size());
    out.data.insert(out.data.end(),reference.original.begin(),reference.original.end());
    out.integer(reference.transforms.size());
    for (const auto &matrix : reference.transforms) {
      for (Vec3 column : matrix.columns) out.point(column);
      out.point(matrix.translation);
    }
  }
  out.integer(checksum(out.data.data(), out.data.size()));
  return std::move(out.data);
}
catch (const std::exception &) {
  return {};
}

static std::optional<EditResult> decode_impl(const uint8_t *data,
                                             size_t size,
                                             std::string *error,
                                             std::vector<double> *spline_bounds)
{
  try {
    if (!data || size < 32 || size > max_bytes)
      throw std::runtime_error("Invalid analytic source size");
    Reader tail{data + size - 8, 8};
    if (checksum(data, size - 8) != tail.integer())
      throw std::runtime_error("Analytic source checksum mismatch");
    Reader in{data, size - 8};
    if (in.integer() != magic)
      throw std::runtime_error("Unsupported analytic source version");
    const uint64_t version = in.integer();
    if (version < 1 || version > 12)
      throw std::runtime_error("Unsupported analytic source version");
    EditResult result;
    auto &m = result.model;
    m.next_id = in.integer();
    m.vertices = in.sequence<Vertex>([&]() {
      Vertex v;
      v.id = in.integer();
      v.position = in.point();
      return v;
    });
    m.curves = in.sequence<Curve>([&]() {
      Curve c;
      c.id = in.integer();
      const auto kind = in.integer();
      if (kind > 4 || (version < 7 && kind > 3) || (version < 5 && kind > 2) ||
          (version < 4 && kind > 1))
        throw std::runtime_error("Unsupported analytic curve type");
      c.kind = CurveKind(kind);
      c.origin = in.point();
      c.u = in.point();
      c.v = in.point();
      if (version >= 4)
        c.w = in.point();
      if (c.kind == CurveKind::BSpline) {
        c.spline = in.spline();
      }
      return c;
    });
    m.edges = in.sequence<Edge>([&]() {
      Edge e;
      e.id = in.integer();
      e.curve = in.integer();
      e.vertices[0] = in.integer();
      e.vertices[1] = in.integer();
      e.start = in.scalar();
      e.end = in.scalar();
      return e;
    });
    m.surfaces = in.sequence<Surface>([&]() {
      Surface s;
      s.id = in.integer();
      const auto kind = in.integer();
      if (kind > 7 || (version < 11 && kind > 6) || (version < 6 && kind > 5) ||
          (version < 5 && kind > 4) ||
          (version < 4 && kind > 3) ||
          (version < 3 && kind > 2) || (version == 1 && kind > 1))
        throw std::runtime_error("Unsupported analytic surface type");
      s.kind = SurfaceKind(kind);
      s.origin = in.point();
      s.u = in.point();
      s.v = in.point();
      s.curve = in.integer();
      s.start = in.scalar();
      s.end = in.scalar();
      if (version >= 2)
        s.w = in.point();
      if (version >= 4) {
        for (Vec3 &coefficient : s.blend)
          coefficient = in.point();
        s.blend_cot = in.scalar();
        s.blend_v_start = in.scalar();
        s.blend_v_end = in.scalar();
      }
      if (version >= 5) {
        s.other_curve = in.integer();
        s.reverse_first = in.integer() != 0;
        s.reverse_second = in.integer() != 0;
      }
      if (s.kind == SurfaceKind::BSpline) {
        s.spline = in.spline_surface();
      }
      return s;
    });
    auto coedge = [&]() {
      Coedge use;
      use.edge = in.integer();
      const auto sense = in.integer();
      if (sense > 1)
        throw std::runtime_error("Invalid coedge sense");
      use.reversed = bool(sense);
      if (version >= 8) {
        const auto has_parameters = in.integer();
        if (has_parameters > 1)
          throw std::runtime_error("Invalid face parameter-curve flag");
        if (has_parameters) {
          use.parameter_tolerance = in.scalar();
          if (version >= 9)
            use.parameter_curve = in.parameter_curve();
          else {
            auto c = std::make_shared<Curve>();
            c->kind = CurveKind::BSpline;
            c->spline = in.spline();
            use.parameter_curve = std::move(c);
          }
        }
      }
      return use;
    };
    m.faces = in.sequence<Face>([&]() {
      Face f;
      f.id = in.integer();
      f.surface = in.integer();
      const auto sense = in.integer();
      if (sense > 1)
        throw std::runtime_error("Invalid face sense");
      f.orientation = sense ? 1 : -1;
      if (version >= 4)
        f.group = in.integer();
      f.outer = in.sequence<Coedge>(coedge);
      f.holes = in.sequence<std::vector<Coedge>>([&]() { return in.sequence<Coedge>(coedge); });
      return f;
    });
    auto id = [&]() { return in.integer(); };
    auto &s = result.selection;
    s.vertices = in.sequence<Id>(id);
    s.edges = in.sequence<Id>(id);
    s.faces = in.sequence<Id>(id);
    const auto mode = in.integer();
    if (mode == 0 || mode > 7)
      throw std::runtime_error("Invalid analytic selection mode");
    s.mode = int(mode);
    s.active = in.integer();
    detail::ScopedParameterCurveProofs proofs;
    if (version == 10 || version == 12) {
      const uint64_t count = in.integer();
      if (count < 16 || count > detail::max_affine_source_bytes || count > in.size-in.cursor)
        throw std::runtime_error("Invalid affine original source size");
      std::vector<uint8_t> original(in.data+in.cursor,in.data+in.cursor+count);
      in.cursor += size_t(count);
      const uint64_t steps = in.integer();
      if (!steps || steps > detail::max_affine_steps || steps > (in.size-in.cursor)/96)
        throw std::runtime_error("Invalid affine source transform count");
      std::vector<Affine> transforms(size_t(steps),Affine{});
      for (auto &matrix : transforms) {
        for (auto &column : matrix.columns) column = in.point();
        matrix.translation = in.point();
      }
      m.affine_source = detail::restore_affine_source(m,std::move(original),std::move(transforms));
      if (!m.affine_source) throw std::runtime_error("Stored affine source does not reproduce current geometry");
    }
    if (in.cursor != in.size ||
        !(spline_bounds ? detail::validate_source_spline_bounds(m, *spline_bounds, error) :
                           validate_source(m, error)))
      return {};
    for (Id value : s.vertices)
      if (!vertex(m, value))
        throw std::runtime_error("Unknown selected vertex");
    for (Id value : s.edges)
      if (!edge(m, value))
        throw std::runtime_error("Unknown selected edge");
    for (Id value : s.faces)
      if (!face(m, value))
        throw std::runtime_error("Unknown selected face");
    if (s.active && !vertex(m, s.active) && !edge(m, s.active) && !face(m, s.active))
      throw std::runtime_error("Unknown active source element");
    return result;
  }
  catch (const std::exception &exception) {
    if (error)
      *error = exception.what();
    return {};
  }
}

std::optional<EditResult> decode(const uint8_t *data, size_t size, std::string *error)
{
  return decode_impl(data, size, error, nullptr);
}

std::optional<ValidatedModel> ValidatedModel::decode(const uint8_t *data,
                                                     size_t size,
                                                     Selection &r_selection,
                                                     std::string *error)
{
  std::vector<double> bounds;
  auto decoded = decode_impl(data, size, error, &bounds);
  if (!decoded) {
    return {};
  }
  r_selection = std::move(decoded->selection);
  ValidatedModel result(std::make_shared<const Model>(std::move(decoded->model)));
  if (!bounds.empty()) {
    result.spline_bounds_ = std::make_shared<const std::vector<double>>(std::move(bounds));
  }
  return result;
}

}  // namespace blender::solid
