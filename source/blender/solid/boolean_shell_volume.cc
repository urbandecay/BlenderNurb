/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_boolean.hh"
#include "SOL_spline.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace blender::solid {
namespace {
struct Vector {
  long double x = 0, y = 0, z = 0;
  Vector operator+(Vector b) const { return {x+b.x,y+b.y,z+b.z}; }
  Vector operator-(Vector b) const { return {x-b.x,y-b.y,z-b.z}; }
  Vector operator*(long double b) const { return {x*b,y*b,z*b}; }
};
Vector wide(Vec3 p) { return {p.x,p.y,p.z}; }
Vector cross_wide(Vector a, Vector b)
{
  return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
long double dot_wide(Vector a, Vector b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
long double magnitude(Vector p) { return std::hypot(p.x,p.y,p.z); }
Vector area_integral(const Curve &c, const Edge &e, Vector reference,
                     long double &work, size_t &visits)
{
  auto visit = [&]() {
    if (++visits > 1048576) throw std::runtime_error("Native volume integration exceeds its span budget");
  };
  visit();
  const long double a = e.start, b = e.end, center = (a+b)/2, half = (b-a)/2;
  const Vector origin = wide(c.origin)-reference;
  const Vector u = wide(c.u), v = wide(c.v), w = wide(c.w);
  if (c.kind == CurveKind::Line || c.kind == CurveKind::Cubic) {
    const Vector q[] = {c.kind == CurveKind::Line ? origin+u*center :
                         origin+u*center+v*(center*center)+w*(center*center*center),
                       c.kind == CurveKind::Line ? u*half :
                         (u+v*(2*center)+w*(3*center*center))*half,
                       c.kind == CurveKind::Line ? Vector{} : (v+w*(3*center))*(half*half),
                       c.kind == CurveKind::Line ? Vector{} : w*(half*half*half)};
    Vector area;
    for (int i = 0; i < 4; ++i)
      for (int j = 1; j < 4; ++j)
        if ((i+j)%2) {
          const Vector term = cross_wide(q[i],q[j])*(static_cast<long double>(j)/(i+j));
          area = area+term; work += magnitude(term);
        }
    return area;
  }
  if (c.kind == CurveKind::Conic) {
    const Vector delta = u*(-2*std::sin(center)*std::sin(half))+
                         v*(2*std::cos(center)*std::sin(half));
    const Vector translation = cross_wide(origin,delta)*.5L;
    const Vector sweep = cross_wide(u,v)*half;
    work += (magnitude(translation)+magnitude(sweep))*(1+std::abs(center));
    return translation+sweep;
  }
  if (c.kind == CurveKind::BSpline && c.spline->degree == 1) {
    std::vector<double> breaks{std::min(e.start,e.end)};
    for (double knot : c.spline->knots) {
      visit();
      if (knot > breaks.front() && knot < std::max(e.start,e.end) && knot != breaks.back())
        breaks.push_back(knot);
    }
    breaks.push_back(std::max(e.start,e.end));
    Vector area;
    for (size_t i = 1; i < breaks.size(); ++i) {
      visit();
      const Vector first = wide(evaluate(c,breaks[i-1]))-reference;
      const Vector last = wide(evaluate(c,breaks[i]))-reference;
      // Positive degree-one rational spans trace a straight segment. This is an
      // exact native span identity, not a sampled replacement of a curved spline.
      const Vector term = cross_wide(first,last)*.5L;
      area = area+term; work += magnitude(term);
    }
    return area*(e.end > e.start ? 1 : -1);
  }
  throw std::runtime_error("Native shell volume does not support this curve family");
}
}  // namespace

std::optional<std::vector<NativeShellVolume>> measure_native_shell_volumes(
    const Model &source, std::span<const Id> selected, double tolerance, std::string *error) try
{
  if (!std::isfinite(tolerance) || tolerance < 0)
    throw std::runtime_error("Native shell volume needs a finite nonnegative volume tolerance");
  std::string message;
  const auto assembly = assemble_native_faces(source,selected,true,&message);
  if (!assembly) throw std::runtime_error(message);
  const Model &model = assembly->model;
  std::map<Id,const Face *> faces;
  std::map<Id,const Edge *> edges;
  std::map<Id,const Curve *> curves;
  for (const Face &f : model.faces) faces.emplace(f.id,&f);
  for (const Edge &e : model.edges) edges.emplace(e.id,&e);
  for (const Curve &c : model.curves) curves.emplace(c.id,&c);
  size_t visits = 0;
  std::vector<NativeShellVolume> result;
  for (const auto &shell : assembly->shells) {
    const Edge &first_edge = *edges.at(faces.at(shell.front())->outer.front().edge);
    const Vector reference = wide(vertex(model,first_edge.vertices[0])->position);
    long double volume = 0, allowance_work = 0, world_scale = 1, local_scale = 0;
    size_t coedges = 0;
    for (Id id : shell) {
      const Face &f = *faces.at(id);
      const Surface &s = *surface(model,f.surface);
      if (s.kind != SurfaceKind::Plane)
        throw std::runtime_error("Native shell volume currently requires planar face supports");
      Vector normal = cross_wide(wide(s.u),wide(s.v));
      const long double size = magnitude(normal);
      if (!(size > 0) || !std::isfinite(size)) throw std::runtime_error("Unresolved native volume plane frame");
      const long double condition = magnitude(wide(s.u))*magnitude(wide(s.v))/size;
      normal = normal*(1/size);
      Vector area;
      auto loop = [&](const std::vector<Coedge> &boundary) {
        for (const Coedge &use : boundary) {
          const Edge &e = *edges.at(use.edge);
          const Curve &c = *curves.at(e.curve);
          long double work = 0;
          area = area+area_integral(c,e,reference,work,visits)*(use.reversed ? -1 : 1);
          allowance_work += work*magnitude(wide(s.origin)-reference)*condition;
          for (Id vertex_id : e.vertices) {
            const Vector p = wide(vertex(model,vertex_id)->position);
            world_scale = std::max(world_scale,magnitude(p));
            local_scale = std::max(local_scale,magnitude(p-reference));
          }
          ++coedges;
        }
      };
      loop(f.outer);
      for (const auto &hole : f.holes) loop(hole);
      volume += f.orientation*dot_wide(wide(s.origin)-reference,normal)*dot_wide(area,normal)/3;
    }
    const long double allowance =
        8192*std::numeric_limits<long double>::epsilon()*allowance_work+
        256*std::numeric_limits<double>::epsilon()*world_scale*local_scale*local_scale*coedges;
    const double value = static_cast<double>(volume), margin = static_cast<double>(allowance);
    if (!std::isfinite(value) || !std::isfinite(margin))
      throw std::runtime_error("Native shell volume exceeds numerical range");
    const auto sign = std::abs(volume) <= std::max(allowance,static_cast<long double>(tolerance)) ?
        ShellVolumeSign::Unresolved : volume > 0 ? ShellVolumeSign::Positive : ShellVolumeSign::Negative;
    result.push_back({shell,value,margin,sign});
  }
  return result;
}
catch (const std::exception &exception) {
  if (error) *error = exception.what();
  return {};
}
}  // namespace blender::solid
