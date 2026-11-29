/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_quadric.hh"
#include "SOL_spline.hh"
#include "SOL_parametric.hh"
#include "generator_identity.hh"
#include "quadric_factor.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <numbers>
#include <stdexcept>
#include <span>

namespace blender::solid {
namespace {
using V = std::array<long double, 3>;
V vector(Vec3 p) { return {p.x,p.y,p.z}; }
V subtract(V a, V b) { return {a[0]-b[0],a[1]-b[1],a[2]-b[2]}; }
V cross_long(V a, V b)
{
  return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};
}
long double dot_long(V a, V b)
{
  return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
}  // namespace

namespace {
using E = detail::exact::Expansion;
std::optional<E> exact_product(const E &a, const E &b)
{
  E result;
  for (long double factor : b)
    if (!detail::exact::accumulate_scaled(result,a,factor)) return {};
  return result;
}
std::optional<E> triple(Vec3 a, Vec3 b, Vec3 c)
{
  return detail::exact::product_sum({{a.x,b.y,c.z},{a.y,b.z,c.x},{a.z,b.x,c.y},
                                    {-a.x,b.z,c.y},{-a.y,b.x,c.z},{-a.z,b.y,c.x}});
}
int esign(const E &e) { return e.back() > 0 ? 1 : e.back() < 0 ? -1 : 0; }
long double estimate(const E &e)
{
  long double result = 0; for (long double term : e) result += term; return result;
}

std::optional<E> exact_square_root_of_negative(const E &value)
{
  const auto residual = [&](const E &root) -> std::optional<E> {
    const auto squared = exact_product(root, root);
    E difference = value;
    if (!squared || !detail::exact::accumulate_scaled(difference, *squared, 1)) {
      return {};
    }
    return difference;
  };
  const long double proposal = std::sqrt(-estimate(value));
  if (!(proposal > 0) || !std::isfinite(proposal)) {
    return {};
  }
  const auto initial = residual({proposal});
  if (initial && !esign(*initial)) {
    return E{proposal};
  }
  // Every term is dyadic. If the exact square root is dyadic, its
  // lowest set bit cannot be below half this lower exponent bound.
  int lowest_exponent = std::numeric_limits<int>::max();
  for (const long double term : value) {
    if (term != 0) {
      int exponent;
      std::frexp(term, &exponent);
      lowest_exponent = std::min(
          lowest_exponent, exponent - std::numeric_limits<long double>::digits);
    }
  }
  const int high = std::ilogb(proposal) + 1;
  const int low = int(std::floor(lowest_exponent / 2.));
  if (high - low > 1024) {
    return {};
  }
  E root{0};
  for (int bit = high; bit >= low; --bit) {
    E candidate = root;
    const long double place = std::ldexp(1.L, bit);
    if (!(place > 0) || !detail::exact::add_exact(candidate, place)) {
      return {};
    }
    const auto difference = residual(candidate);
    if (!difference) {
      return {};
    }
    const int sign = esign(*difference);
    if (!sign) {
      return candidate;
    }
    if (sign < 0) {
      root = std::move(candidate);
    }
  }
  return {};
}

bool invertible_cone_carrier(const Curve &base, Vec3 apex)
{
  if (base.kind != CurveKind::Conic) {
    return false;
  }
  auto determinant = triple(base.u, base.v, base.origin);
  const auto offset = triple(base.u, base.v, apex);
  return determinant && offset && detail::exact::accumulate_scaled(*determinant, *offset, -1) &&
         esign(*determinant);
}

/** Cofactor coordinates for p-apex (or an untranslated direction). The
 * middle cofactor has reversed sense, which cancels in every product here. */
std::optional<std::array<E, 3>> cone_coordinates(const Curve &base,
                                                  Vec3 apex,
                                                  Vec3 p,
                                                  bool direction)
{
  // Keep both subtractions in exact arithmetic. Rounded displacement
  // vectors can make a near-support point appear to be exactly incident.
  const auto radial = [&](Vec3 fixed) -> std::optional<E> {
    auto value = triple(p, fixed, base.origin);
    const auto offset = triple(p, fixed, apex);
    if (!value || !offset || !detail::exact::accumulate_scaled(*value, *offset, -1)) {
      return {};
    }
    if (!direction) {
      const auto center = triple(apex, fixed, base.origin);
      if (!center || !detail::exact::accumulate_scaled(*value, *center, -1)) {
        return {};
      }
    }
    return value;
  };
  auto x = radial(base.v), y = radial(base.u), z = triple(base.u, base.v, p);
  if (!x || !y || !z) {
    return {};
  }
  if (!direction) {
    const auto offset = triple(base.u, base.v, apex);
    if (!offset || !detail::exact::accumulate_scaled(*z, *offset, -1)) {
      return {};
    }
  }
  return std::array{std::move(*x), std::move(*y), std::move(*z)};
}

std::optional<E> cone_form(const std::array<E, 3> &a, const std::array<E, 3> &b)
{
  E value{0};
  for (int i = 0; i < 3; ++i) {
    const auto product = exact_product(a[i], b[i]);
    if (!product || !detail::exact::accumulate_scaled(value, *product, i == 2 ? -1 : 1)) {
      return {};
    }
  }
  return value;
}
}

std::optional<int> point_cone_support_sign(const Curve &base, Vec3 apex, Vec3 point)
{
  if (!invertible_cone_carrier(base, apex)) {
    return {};
  }
  const auto coordinates = cone_coordinates(base, apex, point, false);
  const auto residual = coordinates ? cone_form(*coordinates, *coordinates) : std::nullopt;
  return residual ? std::optional(esign(*residual)) : std::nullopt;
}

std::optional<int> point_quadric_sign(Vec3 point, const Surface &s, std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if ((s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder) ||
      !finite(point) || !finite(s.origin) || !finite(s.u) || !finite(s.v) || !finite(s.w))
    throw std::runtime_error("Invalid point/quadric geometry");
  auto require = [](bool ok) {
    if (!ok) throw std::runtime_error("Point/quadric exact arithmetic exceeded its range");
  };
  const auto determinant = triple(s.u,s.v,s.w);
  require(bool(determinant));
  if (!esign(*determinant)) throw std::runtime_error("Singular point/quadric frame");
  E residual{0};
  const std::array<Vec3,3> frame{s.u,s.v,s.w};
  for (int i = 0; i < (s.kind == SurfaceKind::Sphere ? 3 : 2); ++i) {
    auto coordinate = triple(point,frame[(i+1)%3],frame[(i+2)%3]);
    const auto origin = triple(s.origin,frame[(i+1)%3],frame[(i+2)%3]);
    require(coordinate && origin);
    require(detail::exact::accumulate_scaled(*coordinate,*origin,-1));
    const auto square = exact_product(*coordinate,*coordinate);
    require(bool(square)); require(detail::exact::accumulate_scaled(residual,*square,1));
  }
  const auto square = exact_product(*determinant,*determinant);
  require(bool(square)); require(detail::exact::accumulate_scaled(residual,*square,-1));
  return esign(residual);
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

static std::optional<bool> curve_inside_quadric(const Curve &curve,
                                                const Edge &trim,
                                                const Surface &s,
                                                Vec3 displacement,
                                                bool strict,
                                                std::string *error) try
{
  if (curve.kind != CurveKind::Line && curve.kind != CurveKind::Conic) return false;
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if ((s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder) ||
      !finite(curve.origin) || !finite(curve.u) ||
      (curve.kind == CurveKind::Conic && !finite(curve.v)) ||
      !finite(s.origin) || !finite(s.u) || !finite(s.v) || !finite(s.w) ||
      !std::isfinite(trim.start) || !std::isfinite(trim.end) || trim.start == trim.end)
    throw std::runtime_error("Invalid curve/closed quadric geometry");
  auto require = [](bool ok) {
    if (!ok) throw std::runtime_error("Curve/closed quadric arithmetic exceeded its range");
  };
  const auto outside = [strict](const E &residual) {
    const int sign = esign(residual);
    return sign > 0 || (strict && sign == 0);
  };
  const auto det = triple(s.u,s.v,s.w);
  require(bool(det));
  if (!esign(*det)) throw std::runtime_error("Singular curve/closed quadric frame");
  const auto det2 = exact_product(*det,*det); require(bool(det2));
  const std::array<Vec3,3> frame{s.u,s.v,s.w};
  std::array<E,3> p,a,b;
  const int dimensions = s.kind == SurfaceKind::Sphere ? 3 : 2;
  for (int i = 0; i < dimensions; ++i) {
    auto position = triple(curve.origin,frame[(i+1)%3],frame[(i+2)%3]);
    const auto origin = triple(s.origin,frame[(i+1)%3],frame[(i+2)%3]);
    const auto u = triple(curve.u,frame[(i+1)%3],frame[(i+2)%3]);
    require(position && origin && u);
    require(detail::exact::accumulate_scaled(*position,*origin,-1));
    if (displacement != Vec3{}) {
      const auto shift = triple(displacement, frame[(i+1)%3], frame[(i+2)%3]);
      require(shift && detail::exact::accumulate_scaled(*position, *shift, 1));
    }
    p[i] = *position; a[i] = *u;
    if (curve.kind == CurveKind::Conic) {
      const auto v = triple(curve.v,frame[(i+1)%3],frame[(i+2)%3]);
      require(bool(v)); b[i] = *v;
    }
  }
  if (curve.kind == CurveKind::Line) {
    for (double parameter : {trim.start,trim.end}) {
      E value{0};
      for (int i = 0; i < dimensions; ++i) {
        E coordinate = p[i];
        require(detail::exact::accumulate_scaled(coordinate,a[i],parameter));
        const auto square = exact_product(coordinate,coordinate); require(bool(square));
        require(detail::exact::accumulate_scaled(value,*square,1));
      }
      require(detail::exact::accumulate_scaled(value,*det2,-1));
      if (outside(value)) return false;
    }
    return true;
  }
  // Twice Q = C + A cos(t) + B sin(t) + D cos(2t) + E sin(2t).
  // Every combination of the four oscillating terms in [-1,1] bounds Q.
  std::array<E,5> coefficients;
  for (auto &value : coefficients) value = E{0};
  require(detail::exact::accumulate_scaled(coefficients[0],*det2,-2));
  for (int i = 0; i < dimensions; ++i) {
    const auto pp = exact_product(p[i],p[i]), aa = exact_product(a[i],a[i]),
               bb = exact_product(b[i],b[i]), pa = exact_product(p[i],a[i]),
               pb = exact_product(p[i],b[i]), ab = exact_product(a[i],b[i]);
    require(pp && aa && bb && pa && pb && ab);
    require(detail::exact::accumulate_scaled(coefficients[0],*pp,2) &&
            detail::exact::accumulate_scaled(coefficients[0],*aa,1) &&
            detail::exact::accumulate_scaled(coefficients[0],*bb,1) &&
            detail::exact::accumulate_scaled(coefficients[1],*pa,4) &&
            detail::exact::accumulate_scaled(coefficients[2],*pb,4) &&
            detail::exact::accumulate_scaled(coefficients[3],*aa,1) &&
            detail::exact::accumulate_scaled(coefficients[3],*bb,-1) &&
            detail::exact::accumulate_scaled(coefficients[4],*ab,2));
  }
  for (int corner = 0; corner < 16; ++corner) {
    E value = coefficients[0];
    for (int i = 0; i < 4; ++i)
      require(detail::exact::accumulate_scaled(value,coefficients[i+1],corner & (1 << i) ? 1 : -1));
    if (outside(value)) return false;
  }
  return true;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<bool> curve_in_closed_quadric(
    const Curve &curve, const Edge &trim, const Surface &support, std::string *error)
{
  return curve_inside_quadric(curve, trim, support, {}, false, error);
}

bool curve_in_open_quadric(
    const Curve &curve, const Edge &trim, const Surface &support, double padding)
{
  if (!std::isfinite(padding) || padding < 0) {
    return false;
  }
  const int corners = padding == 0 ? 1 : 8;
  for (int corner = 0; corner < corners; ++corner) {
    Vec3 displacement;
    for (int axis = 0; axis < 3; ++axis) {
      displacement[axis] = corner & (1 << axis) ? padding : -padding;
    }
    if (!curve_inside_quadric(curve, trim, support, displacement, true, nullptr).value_or(false)) {
      return false;
    }
  }
  return true;
}

static std::optional<int> norm_plane_side(const E &constant,std::span<const E> axes,bool strict)
{
  if (!esign(constant)) return 0;
  auto bound = exact_product(constant,constant);
  if (!bound) return {};
  for (const auto &axis : axes) {
    const auto square = exact_product(axis,axis);
    if (!square || !detail::exact::accumulate_scaled(*bound,*square,-1)) return {};
  }
  return (strict ? esign(*bound) > 0 : esign(*bound) >= 0) ? esign(constant) : 0;
}

static std::optional<int> conic_plane_side(
    const Curve &c,const Surface &plane,bool strict,std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if (c.kind != CurveKind::Conic || plane.kind != SurfaceKind::Plane ||
      !finite(c.origin) || !finite(c.u) || !finite(c.v) ||
      !finite(plane.origin) || !finite(plane.u) || !finite(plane.v))
    throw std::runtime_error("Invalid conic/plane side geometry");
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Conic plane side arithmetic exceeded range"); };
  auto independent = [&](Vec3 u,Vec3 v) {
    bool nonzero = false;
    for (Vec3 axis : {Vec3{1,0,0},Vec3{0,1,0},Vec3{0,0,1}}) {
      const auto minor = triple(u,v,axis); require(bool(minor));
      nonzero = nonzero || esign(*minor) != 0;
    }
    return nonzero;
  };
  if (!independent(c.u,c.v) || !independent(plane.u,plane.v))
    throw std::runtime_error("Degenerate conic/plane side frame");
  Curve constant; constant.origin = c.origin;
  Curve u; u.origin = plane.origin; u.u = c.u;
  Curve v; v.origin = plane.origin; v.u = c.v;
  const auto C = detail::exact::line_plane_value(plane,constant,0),
             A = detail::exact::line_plane_value(plane,u,1),
             B = detail::exact::line_plane_value(plane,v,1);
  require(C && A && B);
  const std::array<E,2> axes{*A,*B};
  const auto side = norm_plane_side(*C,axes,strict); require(bool(side));
  return side;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<int> conic_plane_support_side(
    const Curve &c,const Surface &plane,std::string *error)
{
  return conic_plane_side(c,plane,false,error);
}

std::optional<int> conic_plane_support_strict_side(
    const Curve &c,const Surface &plane,std::string *error)
{
  return conic_plane_side(c,plane,true,error);
}

std::optional<int> quadric_plane_support_strict_side(
    const Surface &s,const Surface &plane,std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if ((s.kind != SurfaceKind::Cylinder && s.kind != SurfaceKind::Sphere) ||
      plane.kind != SurfaceKind::Plane || !finite(s.origin) || !finite(s.u) ||
      !finite(s.v) || !finite(s.w) || !finite(plane.origin) || !finite(plane.u) || !finite(plane.v))
    throw std::runtime_error("Invalid quadric/plane side geometry");
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Quadric plane side arithmetic exceeded range"); };
  const auto det = triple(s.u,s.v,s.w); require(bool(det));
  if (!esign(*det)) throw std::runtime_error("Singular quadric side frame");
  std::array<E,3> alpha; const std::array<Vec3,3> frame{s.u,s.v,s.w};
  bool normal_nonzero = false;
  for (int i = 0; i < 3; ++i) {
    Curve axis; axis.origin = plane.origin; axis.u = frame[i];
    const auto value = detail::exact::line_plane_value(plane,axis,1); require(bool(value));
    alpha[i] = *value; normal_nonzero = normal_nonzero || esign(*value) != 0;
  }
  // An invertible frame maps a nonzero plane normal to a nonzero alpha.
  if (!normal_nonzero) throw std::runtime_error("Degenerate quadric side plane");
  if (s.kind == SurfaceKind::Cylinder && esign(alpha[2])) return 0;
  Curve center; center.origin = s.origin;
  const auto constant = detail::exact::line_plane_value(plane,center,0); require(bool(constant));
  const auto side = norm_plane_side(*constant,
      std::span<const E>(alpha.data(),s.kind == SurfaceKind::Sphere ? 3 : 2),true);
  require(bool(side)); return side;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<bool> quadric_supports_separated_on_axis(
    const Surface &a,const Surface &b,Vec3 axis,std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  auto valid = [&](const Surface &s) {
    return (s.kind == SurfaceKind::Sphere || s.kind == SurfaceKind::Cylinder) &&
           finite(s.origin) && finite(s.u) && finite(s.v) && finite(s.w);
  };
  if (!valid(a) || !valid(b) || !finite(axis) || (axis.x == 0 && axis.y == 0 && axis.z == 0))
    throw std::runtime_error("Invalid quadric separation geometry or axis");
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Quadric separation arithmetic exceeded range"); };
  auto dot = [&](Vec3 p) {
    const auto value = detail::exact::product_sum({{axis.x,p.x},{axis.y,p.y},{axis.z,p.z}});
    require(bool(value)); return *value;
  };
  std::array<E,2> h{E{0},E{0}}; bool unbounded = false;
  const std::array<const Surface*,2> supports{&a,&b};
  for (int k = 0; k < 2; ++k) {
    const auto &s = *supports[k]; const auto det = triple(s.u,s.v,s.w); require(bool(det));
    if (!esign(*det)) throw std::runtime_error("Singular quadric separation frame");
    const std::array<Vec3,3> frame{s.u,s.v,s.w};
    for (int i = 0; i < 3; ++i) {
      const auto projection = dot(frame[i]);
      if (s.kind == SurfaceKind::Cylinder && i == 2) {
        unbounded = unbounded || esign(projection) != 0; continue;
      }
      const auto square = exact_product(projection,projection); require(bool(square));
      require(detail::exact::accumulate_scaled(h[k],*square,1));
    }
  }
  if (unbounded) return false;
  auto d = dot(b.origin); const auto first = dot(a.origin);
  require(detail::exact::accumulate_scaled(d,first,-1));
  auto t = exact_product(d,d); require(bool(t));
  require(detail::exact::accumulate_scaled(*t,h[0],-1) &&
          detail::exact::accumulate_scaled(*t,h[1],-1));
  // Both sides of T > 2*sqrt(H1*H2) must be nonnegative before squaring.
  if (esign(*t) <= 0) return false;
  auto difference = exact_product(*t,*t); const auto product = exact_product(h[0],h[1]);
  require(difference && product);
  require(detail::exact::accumulate_scaled(*difference,*product,-4));
  return esign(*difference) > 0;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<SurfaceIntersection> intersect_plane_cylinder_generators(
    const Surface &plane,const Surface &s,std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if (s.kind != SurfaceKind::Cylinder || plane.kind != SurfaceKind::Plane ||
      !finite(s.origin) || !finite(s.u) || !finite(s.v) || !finite(s.w) ||
      !finite(plane.origin) || !finite(plane.u) || !finite(plane.v))
    throw std::runtime_error("Invalid cylinder generator section geometry");
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Cylinder generator arithmetic exceeded range"); };
  const auto det = triple(s.u,s.v,s.w); require(bool(det));
  if (!esign(*det)) throw std::runtime_error("Singular cylinder generator frame");
  std::array<E,3> alpha; const std::array<Vec3,3> frame{s.u,s.v,s.w};
  bool normal_nonzero = false;
  for (int i = 0; i < 3; ++i) {
    Curve axis; axis.origin = plane.origin; axis.u = frame[i];
    const auto value = detail::exact::line_plane_value(plane,axis,1); require(bool(value));
    alpha[i] = *value; normal_nonzero = normal_nonzero || esign(*value) != 0;
  }
  if (!normal_nonzero) throw std::runtime_error("Degenerate cylinder generator plane");
  const auto unresolved = [] { return SurfaceIntersection{SurfaceIntersectionState::Uncertain}; };
  if (esign(alpha[2])) return unresolved();
  Curve center; center.origin = s.origin;
  const auto constant = detail::exact::line_plane_value(plane,center,0); require(bool(constant));
  auto h = exact_product(alpha[0],alpha[0]); const auto bb = exact_product(alpha[1],alpha[1]);
  const auto cc = exact_product(*constant,*constant); require(h && bb && cc);
  require(detail::exact::accumulate_scaled(*h,*bb,1));
  if (esign(*h) <= 0) throw std::runtime_error("Degenerate radial generator projection");
  auto discriminant = *h;
  require(detail::exact::accumulate_scaled(discriminant,*cc,-1));
  const int sign = esign(discriminant);
  if (sign < 0) return SurfaceIntersection{};
  // Exact signs above determine the branch count. Only line coordinates use
  // rounded coefficients and a square root; no trig inversion or normalizing
  // a rounded plane normal decides whether a branch exists.
  long double a = estimate(alpha[0]), b = estimate(alpha[1]), c = estimate(*constant);
  const long double scale = std::max({std::abs(a),std::abs(b),std::abs(c)});
  if (!(scale > 0) || !std::isfinite(scale)) return unresolved();
  a /= scale; b /= scale; c /= scale;
  const long double denominator = a*a+b*b;
  const long double g = estimate(discriminant);
  if (!(denominator > 0) || !std::isfinite(denominator) || g < 0 || !std::isfinite(g) ||
      (sign > 0 && !(g > 0))) return unresolved();
  const long double root = sign ? std::sqrt(g)/scale : 0;
  if (!std::isfinite(root)) return unresolved();
  SurfaceIntersection result; result.state = SurfaceIntersectionState::Curves; result.tangent = sign == 0;
  for (int branch : {1,-1}) {
    const long double x = (-c*a-branch*root*b)/denominator;
    const long double y = (-c*b+branch*root*a)/denominator;
    if (!std::isfinite(x) || !std::isfinite(y)) return unresolved();
    Vec3 origin;
    for (int i = 0; i < 3; ++i)
      origin[i] = double((long double)s.origin[i]+x*s.u[i]+y*s.v[i]);
    if (!finite(origin)) return unresolved();
    const Curve line{0,CurveKind::Line,origin,s.w};
    // Rounded construction must still pass the existing complete polynomial
    // support check (dimensionless local-frame residual, not world tolerance).
    if (!curve_on_quadric(line,Edge{0,0,{},-1,1},s)) return unresolved();
    if (!result.curves.empty() && result.curves.front().origin == origin) return unresolved();
    result.curves.push_back(line);
    if (!sign) break;
  }
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<std::array<detail::ExactPlaneEquation, 2>>
detail::factor_cylinder_intersection_equations(const Surface &first, const Surface &second)
try {
  using namespace exact;
  using Row = ExactPlaneEquation;
  using Matrix = std::array<Row, 4>;
  const auto add_product = [](E &sum, const E &a, const E &b, int sign) {
    const auto product = exact_product(a, b);
    if (!product || !accumulate_scaled(sum, *product, sign)) {
      throw std::runtime_error("Cylinder factor arithmetic exceeded its exact range");
    }
  };
  const auto form = [&](const Surface &s) {
    if (s.kind != SurfaceKind::Cylinder) {
      throw std::runtime_error("Expected a Cylinder");
    }
    const auto det = triple(s.u, s.v, s.w);
    if (!det || !esign(*det)) {
      throw std::runtime_error("Invalid Cylinder frame");
    }
    const auto denominator = exact_product(*det, *det);
    if (!denominator) {
      throw std::runtime_error("Cylinder factor denominator exceeded its range");
    }
    Matrix matrix;
    for (const auto &axes : {std::pair{s.v, s.w}, std::pair{s.w, s.u}}) {
      Row cofactor;
      cofactor[3] = {0};
      for (int k = 0; k < 3; ++k) {
        const int i = (k + 1) % 3, j = (k + 2) % 3;
        const auto entry = product_sum(
            {{axes.first[i], axes.second[j]}, {-axes.first[j], axes.second[i]}});
        if (!entry || !accumulate_scaled(cofactor[3], *entry, -s.origin[k])) {
          throw std::runtime_error("Cylinder factor cofactor exceeded its range");
        }
        cofactor[k] = *entry;
      }
      for (int i = 0; i < 4; ++i) {
        for (int j = i; j < 4; ++j) {
          add_product(matrix[i][j], cofactor[i], cofactor[j], 1);
        }
      }
    }
    if (!accumulate_scaled(matrix[3][3], *denominator, -1)) {
      throw std::runtime_error("Cylinder factor constant exceeded its range");
    }
    return std::pair{std::move(matrix), *denominator};
  };
  const auto [a, den_a] = form(first);
  const auto [b, den_b] = form(second);
  Matrix difference;
  for (int i = 0; i < 4; ++i) {
    for (int j = i; j < 4; ++j) {
      add_product(difference[i][j], a[i][j], den_b, 1);
      add_product(difference[i][j], b[i][j], den_a, -1);
      if (i != j) difference[j][i] = difference[i][j];
    }
  }

  // A product of two distinct real plane equations has rank two, with
  // a negative principal minor. Verify the other rows against that basis.
  for (int i = 0; i < 4; ++i) {
    for (int j = i + 1; j < 4; ++j) {
      const Row &l = difference[i], &r = difference[j];
      E minor;
      add_product(minor, l[i], r[j], 1);
      add_product(minor, l[j], l[j], -1);
      if (esign(minor) >= 0) continue;
      for (int k = 0; k < 4; ++k) {
        if (k == i || k == j) continue;
        E alpha, beta;
        add_product(alpha, r[j], l[k], 1);
        add_product(alpha, l[j], r[k], -1);
        add_product(beta, l[i], r[k], 1);
        add_product(beta, l[j], l[k], -1);
        for (int m = k; m < 4; ++m) {
          if (m == i || m == j) continue;
          E residual;
          add_product(residual, alpha, l[m], 1);
          add_product(residual, beta, r[m], 1);
          add_product(residual, minor, difference[k][m], -1);
          if (esign(residual)) return {};
        }
      }

      std::array<Row, 2> factors{l, r};
      if (esign(l[i]) || esign(r[j])) {
        const bool swap_rows = !esign(l[i]);
        const Row &u = swap_rows ? r : l, &v = swap_rows ? l : r;
        const E &diagonal = u[swap_rows ? j : i], &off_diagonal = l[j];
        const auto root = exact_square_root_of_negative(minor);
        if (!root) {
          return {};
        }
        for (int branch = 0; branch < 2; ++branch) {
          auto term = off_diagonal;
          if (!accumulate_scaled(term, *root, branch == 0 ? 1 : -1)) return {};
          for (int k = 0; k < 4; ++k) {
            E factor;
            add_product(factor, diagonal, v[k], 1);
            add_product(factor, term, u[k], -1);
            factors[branch][k] = std::move(factor);
          }
        }
      }
      return factors;
    }
  }
  return {};
}
catch (const std::exception &) {
  return {};
}

std::optional<Surface> detail::representable_factor_plane(const ExactPlaneEquation &row)
{
  using namespace exact;
  // Use a common power-of-two scale to keep the plane coefficients
  // in range without introducing a rounding-dependent plane.
  std::array<long double, 3> magnitude;
  for (int k = 0; k < 3; ++k) magnitude[k] = std::abs(estimate(row[k]));
  const int axis = int(std::max_element(magnitude.begin(), magnitude.end()) -
                       magnitude.begin());
  if (!(magnitude[axis] > 0) || !std::isfinite(magnitude[axis])) return {};
  const long double scale = std::scalbn(1.L, -std::ilogb(magnitude[axis]));
  Vec3 normal;
  for (int k = 0; k < 3; ++k) {
    E scaled;
    if (!accumulate_scaled(scaled, row[k], scale * esign(row[axis]))) return {};
    const auto value = rounded_ratio(scaled, {1});
    if (!value || !add_exact(scaled, -*value) || esign(scaled)) return {};
    normal[k] = *value;
  }
  Surface result;
  bool origin_found = false;
  for (int k = 0; k < 3; ++k) {
    if (!normal[k]) continue;
    E numerator;
    if (!accumulate_scaled(numerator, row[3], -1)) return {};
    const auto offset = rounded_ratio(numerator, row[k]);
    auto residual = row[3];
    if (offset && accumulate_scaled(residual, row[k], *offset) && !esign(residual)) {
      result.origin[k] = *offset;
      origin_found = true;
      break;
    }
  }
  if (!origin_found) return {};
  const int k = (axis + 1) % 3, m = (axis + 2) % 3;
  result.u[axis] = -normal[k];
  result.u[k] = normal[axis];
  result.v[axis] = -normal[m];
  result.v[m] = normal[axis];
  return result;
}

std::optional<std::array<Surface, 2>> factor_cylinder_intersection_planes(const Surface &first,
                                                                         const Surface &second)
{
  const auto equations = detail::factor_cylinder_intersection_equations(first, second);
  if (!equations) {
    return {};
  }
  const auto a = detail::representable_factor_plane((*equations)[0]);
  const auto b = detail::representable_factor_plane((*equations)[1]);
  return a && b ? std::optional(std::array{*a, *b}) : std::nullopt;
}

std::optional<detail::CylinderFactorConic> detail::cylinder_factor_conic(
    const Surface &cylinder, const ExactPlaneEquation &factor)
{
  if (cylinder.kind != SurfaceKind::Cylinder) {
    return {};
  }
  auto denominator = factor_plane_value(factor, cylinder.w, false);
  if (!denominator || !esign(*denominator)) {
    return {};
  }
  const std::array radial{cylinder.origin, cylinder.u, cylinder.v};
  CylinderFactorConic result;
  result.denominator = std::move(*denominator);
  for (int term = 0; term < 3; ++term) {
    const auto offset = factor_plane_value(factor, radial[term], term == 0);
    if (!offset) {
      return {};
    }
    for (int axis = 0; axis < 3; ++axis) {
      auto &coordinate = result.coefficients[term][axis];
      if (!exact::accumulate_scaled(coordinate, result.denominator, radial[term][axis]) ||
          !exact::accumulate_scaled(coordinate, *offset, -cylinder.w[axis]))
      {
        return {};
      }
    }
  }
  return result;
}

std::optional<detail::CylinderChartGenerator> detail::cylinder_chart_generator(
    const Surface &cylinder, Vec3 radial, double height, double speed)
{
  CylinderChartGenerator line;
  for (int axis = 0; axis < 3; ++axis) {
    auto origin = exact::product_sum(
        {{cylinder.origin[axis]}, {radial[axis]}, {cylinder.w[axis], height}});
    auto direction = exact::product_sum({{cylinder.w[axis], speed}});
    if (!origin || !direction) return {};
    line.origin[axis] = std::move(*origin);
    line.direction[axis] = std::move(*direction);
  }
  return line;
}

std::optional<std::array<E, 2>> detail::factor_generator_equation(
    const ExactPlaneEquation &factor, const CylinderChartGenerator &line)
{
  std::array<E, 2> equation{factor[3], E{0}};
  const std::array coefficients{&line.origin, &line.direction};
  for (int term = 0; term < 2; ++term) {
    for (int axis = 0; axis < 3; ++axis) {
      const auto contribution = exact_product(factor[axis], (*coefficients[term])[axis]);
      if (!contribution || !exact::accumulate_scaled(equation[term], *contribution, 1)) {
        return {};
      }
    }
  }
  return equation;
}

std::optional<Curve> detail::rounded_factor_conic(const CylinderFactorConic &conic)
{
  Curve result{0, CurveKind::Conic};
  const std::array terms{&result.origin, &result.u, &result.v};
  for (int term = 0; term < 3; ++term) {
    for (int axis = 0; axis < 3; ++axis) {
      const auto value = exact::rounded_ratio(conic.coefficients[term][axis], conic.denominator);
      if (!value) {
        return {};
      }
      (*terms[term])[axis] = *value;
    }
  }
  return result;
}

static std::optional<std::array<E, 3>> factor_cardinal_numerators(
    const detail::CylinderFactorConic &conic, int phase)
{
  if (phase < 0 || phase >= 4) {
    return {};
  }
  auto point = conic.coefficients[0];
  for (int axis = 0; axis < 3; ++axis) {
    if (!detail::exact::accumulate_scaled(
            point[axis], conic.coefficients[1 + phase % 2][axis], phase < 2 ? 1 : -1))
    {
      return {};
    }
  }
  return point;
}

std::optional<Vec3> detail::factor_conic_cardinal_point(const CylinderFactorConic &conic, int phase)
{
  const auto numerator = factor_cardinal_numerators(conic, phase);
  if (!numerator) return {};
  Vec3 point;
  for (int axis = 0; axis < 3; ++axis) {
    const auto value = exact::rounded_ratio((*numerator)[axis], conic.denominator);
    if (!value) {
      return {};
    }
    point[axis] = *value;
  }
  return point;
}

bool detail::factor_conic_cardinal_matches_line(const CylinderFactorConic &conic,
                                               int phase,
                                               const Curve &line,
                                               const exact::Expansion &constant,
                                               const exact::Expansion &slope)
{
  if (line.kind != CurveKind::Line) {
    return false;
  }
  CylinderChartGenerator coefficients;
  for (int axis = 0; axis < 3; ++axis) {
    coefficients.origin[axis] = {line.origin[axis]};
    coefficients.direction[axis] = {line.u[axis]};
  }
  return factor_conic_cardinal_matches_line(conic, phase, coefficients, constant, slope);
}

bool detail::factor_conic_cardinal_matches_line(const CylinderFactorConic &conic,
                                               int phase,
                                               const CylinderChartGenerator &line,
                                               const exact::Expansion &constant,
                                               const exact::Expansion &slope)
{
  if (constant.empty() || slope.empty() || !esign(slope)) {
    return false;
  }
  const auto numerator = factor_cardinal_numerators(conic, phase);
  const auto axial_constant = exact_product(constant, conic.denominator);
  if (!numerator || !axial_constant) {
    return false;
  }
  for (int axis = 0; axis < 3; ++axis) {
    auto from_origin = (*numerator)[axis];
    const auto origin = exact_product(conic.denominator, line.origin[axis]);
    const auto direction = exact_product(*axial_constant, line.direction[axis]);
    if (!origin || !direction || !exact::accumulate_scaled(from_origin, *origin, -1)) {
      return false;
    }
    auto residual = exact_product(from_origin, slope);
    if (!residual || !exact::accumulate_scaled(*residual, *direction, 1) ||
        esign(*residual))
    {
      return false;
    }
  }
  return true;
}

std::optional<std::vector<int>> detail::factor_conic_cardinal_contacts(
    const CylinderFactorConic &conic, const ExactPlaneEquation &factor)
{
  std::array<E, 3> restriction{E{0}, E{0}, E{0}};
  const auto constant = exact_product(factor[3], conic.denominator);
  if (!constant) {
    return {};
  }
  restriction[0] = *constant;
  for (int term = 0; term < 3; ++term) {
    for (int axis = 0; axis < 3; ++axis) {
      const auto value = exact_product(conic.coefficients[term][axis], factor[axis]);
      if (!value || !exact::accumulate_scaled(restriction[term], *value, 1)) {
        return {};
      }
    }
  }
  std::vector<int> phases;
  for (int phase = 0; phase < 4; ++phase) {
    auto value = restriction[0];
    if (!exact::accumulate_scaled(value, restriction[1 + phase % 2], phase < 2 ? 1 : -1)) {
      return {};
    }
    if (!esign(value)) {
      phases.push_back(phase);
    }
  }
  // Two cardinal zeros exhaust a nonconstant sinusoid. One zero
  // exhausts it only if the perpendicular coefficient also vanishes.
  if (phases.size() == 2 ||
      (phases.size() == 1 && !esign(restriction[2 - phases.front() % 2])))
  {
    return phases;
  }
  if (phases.empty()) {
    E discriminant{0};
    for (int term = 0; term < 3; ++term) {
      const auto square = exact_product(restriction[term], restriction[term]);
      if (!square || !exact::accumulate_scaled(discriminant, *square, term ? 1 : -1)) {
        return {};
      }
    }
    if (esign(discriminant) < 0) {
      return phases;
    }
  }
  return {};
}

std::optional<SurfaceIntersection> intersect_parallel_cylinders(
    const Surface &first,const Surface &second,std::string *error) try
{
  const auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  for (const auto *s : {&first,&second}) {
    if (s->kind != SurfaceKind::Cylinder || !finite(s->origin) || !finite(s->u) || !finite(s->v) || !finite(s->w))
      throw std::runtime_error("Invalid parallel Cylinder support geometry");
    const auto det = triple(s->u,s->v,s->w);
    if (!det || !esign(*det)) throw std::runtime_error("Invalid parallel Cylinder frame or arithmetic range");
  }
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Parallel Cylinder predicate exceeded arithmetic range"); };
  const auto unresolved = [] { return SurfaceIntersection{SurfaceIntersectionState::Uncertain}; };
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3,k = (i+2)%3;
    const auto parallel = detail::exact::product_sum_sign({{first.w[j],second.w[k]},
                                                         {-first.w[k],second.w[j]}});
    require(bool(parallel)); if (*parallel) return unresolved();
  }
  const auto key = [](const Surface &s) {
    return std::array{s.origin.x,s.origin.y,s.origin.z,s.w.x,s.w.y,s.w.z,
                      s.u.x,s.u.y,s.u.z,s.v.x,s.v.y,s.v.z};
  };
  const Surface &a = key(first) < key(second) ? first : second;
  const Surface &b = &a == &first ? second : first;
  const auto det = triple(a.u,a.v,a.w); require(bool(det));
  auto nx = triple(b.origin,a.v,a.w), ny = triple(b.origin,a.w,a.u);
  const auto ox = triple(a.origin,a.v,a.w), oy = triple(a.origin,a.w,a.u);
  require(nx && ny && ox && oy);
  require(detail::exact::accumulate_scaled(*nx,*ox,-1) && detail::exact::accumulate_scaled(*ny,*oy,-1));
  auto radius2 = exact_product(*nx,*nx);
  const auto yy = exact_product(*ny,*ny), det2 = exact_product(*det,*det);
  require(radius2 && yy && det2);
  require(detail::exact::accumulate_scaled(*radius2,*yy,1));
  double radius_scale_a = 1, radius_scale_b = 1;
  if (a.u != b.u || a.v != b.v) {
    int pivot = 0;
    for (int i = 1; i < 3; ++i) {
      if (std::abs(a.u[i]) > std::abs(a.u[pivot])) {
        pivot = i;
      }
    }
    radius_scale_a = a.u[pivot];
    radius_scale_b = b.u[pivot];
    for (const auto &[an, bn] : {std::pair{a.u, b.u}, std::pair{a.v, b.v}}) {
      for (int i = 0; i < 3; ++i) {
        const auto residual = detail::exact::product_sum_sign(
            {{radius_scale_a, bn[i]}, {-radius_scale_b, an[i]}});
        require(bool(residual));
        if (*residual) return unresolved();
      }
    }
  }
  const bool equal_radii = std::abs(radius_scale_a) == std::abs(radius_scale_b);
  if (!esign(*radius2)) {
    return equal_radii ? SurfaceIntersection{SurfaceIntersectionState::Coincident} :
                         SurfaceIntersection{};
  }
  E discriminant{0};
  long double along = .5, across = 0;
  if (equal_radii) {
    require(detail::exact::accumulate_scaled(discriminant,*det2,4) &&
            detail::exact::accumulate_scaled(discriminant,*radius2,-1));
    const long double r = estimate(*radius2), h = estimate(discriminant);
    if (esign(discriminant) < 0) return SurfaceIntersection{};
    if (!std::isfinite(r) || !(r > 0) || !std::isfinite(h) || h < 0 || (esign(discriminant) > 0 && !(h > 0))) return unresolved();
    across = .5L * std::sqrt(h) / std::sqrt(r);
  }
  else {
    // In a's affine section, the cylinders have radial equations |x|²=1
    // and |x-c|²=(q/p)². Preserve the exact sign of the chord discriminant.
    const auto pp = detail::exact::product_sum({{radius_scale_a, radius_scale_a}});
    const auto qq = detail::exact::product_sum({{radius_scale_b, radius_scale_b}});
    require(pp && qq);
    const auto radius_a = exact_product(*det2, *pp);
    const auto radius_b = exact_product(*det2, *qq);
    const auto center2 = exact_product(*radius2, *pp);
    require(radius_a && radius_b && center2);
    E height = *center2;
    require(detail::exact::accumulate_scaled(height, *radius_a, 1) &&
            detail::exact::accumulate_scaled(height, *radius_b, -1));
    const auto first_term = exact_product(*radius_a, *center2);
    const auto height2 = exact_product(height, height);
    require(first_term && height2 &&
            detail::exact::accumulate_scaled(discriminant, *first_term, 4) &&
            detail::exact::accumulate_scaled(discriminant, *height2, -1));
    if (esign(discriminant) < 0) return SurfaceIntersection{};
    const long double scale = 2 * estimate(*center2);
    const long double balance = estimate(height), h = estimate(discriminant);
    if (!(scale > 0) || !std::isfinite(scale) || !std::isfinite(balance) ||
        !std::isfinite(h) || h < 0 || (esign(discriminant) > 0 && !(h > 0))) return unresolved();
    along = balance / scale;
    across = std::sqrt(h) / scale;
  }
  const int sign = esign(discriminant);
  const long double d = estimate(*det);
  if (!std::isfinite(d) || !d || !std::isfinite(along) || !std::isfinite(across)) return unresolved();
  const long double x = estimate(*nx) / d, y = estimate(*ny) / d;
  SurfaceIntersection result; result.state = SurfaceIntersectionState::Curves; result.tangent = !sign;
  for (const int branch : {-1,1}) {
    const long double u = along*x-branch*across*y, v = along*y+branch*across*x;
    Vec3 origin;
    for (int axis = 0; axis < 3; ++axis)
      origin[axis] = double((long double)a.origin[axis]+u*a.u[axis]+v*a.v[axis]);
    const Curve line{0,CurveKind::Line,origin,a.w};
    if (!finite(origin) || !curve_on_quadric(line,{0,0,{},-1,1},a) ||
        !curve_on_quadric(line,{0,0,{},-1,1},b)) return unresolved();
    if (!result.curves.empty() && result.curves.front().origin == origin) return unresolved();
    result.curves.push_back(line); if (!sign) break;
  }
  return result;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

/** With exactly parallel sweep directions, each transverse intersection of
 * one native radial section with the other support defines a whole generator. */
std::optional<SurfaceIntersection> detail::parallel_affine_support_generators(
    const Surface &first, const Surface &second, ConicQuadricOptions options,
    size_t &visits, std::string *error)
{
  using detail::exact::product_sum_sign;
  for (int i = 0; i < 3; ++i) {
    const int j = (i + 1) % 3, k = (i + 2) % 3;
    if (product_sum_sign({{first.w[j], second.w[k]}, {-first.w[k], second.w[j]}}) != 0) {
      return {};
    }
  }
  const auto key = [](const Surface &s) {
    return std::array{s.origin.x, s.origin.y, s.origin.z,
                      s.u.x, s.u.y, s.u.z, s.v.x, s.v.y, s.v.z, s.w.x, s.w.y, s.w.z};
  };
  const Surface &a = key(first) < key(second) ? first : second;
  const Surface &b = &a == &first ? second : first;
  const Curve radial{0, CurveKind::Conic, a.origin, a.u, a.v};
  const auto intersection = intersect_conic_quadric(
      radial, {0, 0, {}, 0, 2 * std::numbers::pi}, b, options, error);
  if (!intersection) {
    return {};
  }
  visits += intersection->visited;
  if (intersection->intersection.state == EdgePlaneState::Separated) {
    return SurfaceIntersection{};
  }
  if (intersection->intersection.state != EdgePlaneState::Points ||
      (intersection->intersection.parameters.size() != 2 &&
       intersection->intersection.parameters.size() != 4))
  {
    return {};
  }
  SurfaceIntersection result{SurfaceIntersectionState::Curves};
  for (double parameter : intersection->intersection.parameters) {
    const Curve generator{0, CurveKind::Line, evaluate(radial, parameter), a.w};
    if (!curve_on_quadric(generator, {0, 0, {}, -1, 1}, a) ||
        !curve_on_quadric(generator, {0, 0, {}, -1, 1}, b))
    {
      return {};
    }
    result.curves.push_back(generator);
  }
  return result;
}

std::optional<Surface> parallel_cylinder_radical_plane(
    const Surface &first,const Surface &second,std::string *error) try
{
  // The midpoint construction below applies to matching radial bases.
  // Section discovery otherwise uses each cylinder's original equation.
  if (first.u != second.u || first.v != second.v) {
    throw std::runtime_error("Radical Plane construction needs identical radial bases");
  }
  std::string message;
  const auto support = intersect_parallel_cylinders(first,second,&message);
  if (!support || support->state == SurfaceIntersectionState::Uncertain ||
      support->state == SurfaceIntersectionState::Coincident)
    throw std::runtime_error("Radical Plane requires distinct resolved parallel Cylinders: "+message);
  const auto key = [](const Surface &s) {
    return std::array<double,6>{s.origin.x,s.origin.y,s.origin.z,s.w.x,s.w.y,s.w.z};
  };
  const Surface &a = key(first) < key(second) ? first : second;
  const Surface &b = &a == &first ? second : first;
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Radical Plane exact construction exceeded range"); };
  auto nx = triple(b.origin,a.v,a.w), ny = triple(b.origin,a.w,a.u);
  const auto ox = triple(a.origin,a.v,a.w), oy = triple(a.origin,a.w,a.u);
  require(nx && ny && ox && oy);
  require(detail::exact::accumulate_scaled(*nx,*ox,-1) && detail::exact::accumulate_scaled(*ny,*oy,-1));
  auto r = exact_product(*nx,*nx); const auto yy = exact_product(*ny,*ny); require(r && yy);
  require(detail::exact::accumulate_scaled(*r,*yy,1));
  long double x = estimate(*nx), y = estimate(*ny);
  const long double scale = std::max(std::abs(x),std::abs(y));
  require(scale > 0 && std::isfinite(scale)); x /= scale; y /= scale;
  Surface plane; plane.u = a.w;
  for (int axis = 0; axis < 3; ++axis) {
    plane.origin[axis] = double(((long double)a.origin[axis]+b.origin[axis])/2);
    plane.v[axis] = double(-y*a.u[axis]+x*a.v[axis]);
    require(std::isfinite(plane.origin[axis]) && std::isfinite(plane.v[axis]));
  }
  bool rank = false;
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3,k = (i+2)%3;
    const auto minor = detail::exact::product_sum_sign({{plane.u[j],plane.v[k]},{-plane.u[k],plane.v[j]}});
    require(bool(minor)); rank |= *minor != 0;
  }
  require(rank);
  for (int entry = 0; entry < 3; ++entry) {
    const Vec3 value = entry == 0 ? plane.origin : entry == 1 ? plane.u : plane.v;
    auto px = triple(value,a.v,a.w), py = triple(value,a.w,a.u); require(px && py);
    if (!entry) require(detail::exact::accumulate_scaled(*px,*ox,-1) &&
                        detail::exact::accumulate_scaled(*py,*oy,-1));
    const auto xx = exact_product(*nx,*px), yy = exact_product(*ny,*py); require(xx && yy);
    E residual{0};
    require(detail::exact::accumulate_scaled(residual,*xx,2) && detail::exact::accumulate_scaled(residual,*yy,2));
    if (!entry) require(detail::exact::accumulate_scaled(residual,*r,-1));
    if (esign(residual)) throw std::runtime_error("Radical Plane is not exactly representable in the native frame");
  }
  return plane;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

static std::optional<bool> sphere_plane_extrema_safe(
    const SurfaceBounds &box,const Surface &s,const Surface &plane,int side,std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if (s.kind != SurfaceKind::Sphere || plane.kind != SurfaceKind::Plane ||
      !finite(box.min) || !finite(box.max) || !finite(s.origin) || !finite(s.u) ||
      !finite(s.v) || !finite(s.w) || !finite(plane.origin) || !finite(plane.u) || !finite(plane.v))
    throw std::runtime_error("Invalid sphere/plane extrema geometry");
  for (int i = 0; i < 3; ++i) if (box.min[i] > box.max[i])
    throw std::runtime_error("Reversed sphere extrema box");
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Sphere extrema exact arithmetic exceeded range"); };
  const auto det = triple(s.u,s.v,s.w); require(bool(det));
  if (!esign(*det)) throw std::runtime_error("Singular sphere extrema frame");
  std::array<E,3> alpha; const std::array<Vec3,3> frame{s.u,s.v,s.w}; E h{0};
  for (int i = 0; i < 3; ++i) {
    Curve direction; direction.origin = plane.origin; direction.u = frame[i];
    const auto value = detail::exact::line_plane_value(plane,direction,1); require(bool(value));
    alpha[i] = *value;
    const auto square = exact_product(*value,*value); require(bool(square));
    require(detail::exact::accumulate_scaled(h,*square,1));
  }
  if (esign(h) <= 0) throw std::runtime_error("Degenerate sphere extrema plane");
  std::array<E,3> numerator;
  for (int axis = 0; axis < 3; ++axis) {
    numerator[axis] = E{0};
    for (int i = 0; i < 3; ++i)
      require(detail::exact::accumulate_scaled(numerator[axis],alpha[i],frame[i][axis]));
  }
  auto compare = [&](int branch,int axis,double coordinate) {
    E n{0}; require(detail::exact::accumulate_scaled(n,numerator[axis],branch));
    const auto delta = detail::exact::product_sum({{coordinate},{-s.origin[axis]}});
    require(bool(delta)); const int ns = esign(n), ds = esign(*delta);
    if (!ns) return -ds;
    if (!ds || ns != ds) return ns;
    auto difference = exact_product(n,n); const auto d2 = exact_product(*delta,*delta);
    require(difference && d2); const auto scaled = exact_product(*d2,h); require(bool(scaled));
    require(detail::exact::accumulate_scaled(*difference,*scaled,-1));
    return ns*esign(*difference);
  };
  Curve center; center.origin = s.origin;
  const auto constant = detail::exact::line_plane_value(plane,center,0); require(bool(constant));
  auto stationary_sign = [&](int branch) {
    // F at the stationary point is C + branch*sqrt(H). Determine its
    // sign from C and C^2-H without constructing either an extremum or root.
    const int cs = esign(*constant);
    if (!cs || cs == branch) return branch;
    auto difference = exact_product(*constant,*constant); require(bool(difference));
    require(detail::exact::accumulate_scaled(*difference,h,-1));
    return cs*esign(*difference);
  };
  for (int branch : {-1,1}) {
    if (side && stationary_sign(branch) == side) continue;
    bool excluded = false;
    for (int axis = 0; axis < 3; ++axis)
      if (compare(branch,axis,box.min[axis]) < 0 || compare(branch,axis,box.max[axis]) > 0) {
        excluded = true; break;
      }
    if (!excluded) return false;
  }
  return true;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

std::optional<bool> sphere_plane_extrema_outside_box(
    const SurfaceBounds &box,const Surface &s,const Surface &plane,std::string *error)
{
  return sphere_plane_extrema_safe(box,s,plane,0,error);
}

std::optional<bool> sphere_plane_extrema_on_side_or_outside_box(
    const SurfaceBounds &box,const Surface &s,const Surface &plane,int side,std::string *error)
{
  if (side != -1 && side != 1) {
    if (error) *error = "Sphere extrema side must be -1 or +1";
    return {};
  }
  return sphere_plane_extrema_safe(box,s,plane,side,error);
}

std::optional<bool> box_outside_quadric(
    const SurfaceBounds &box,const Surface &s,std::string *error) try
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  if ((s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder) ||
      !finite(box.min) || !finite(box.max) || !finite(s.origin) ||
      !finite(s.u) || !finite(s.v) || !finite(s.w))
    throw std::runtime_error("Invalid box/quadric geometry");
  Vec3 center;
  for (int axis = 0; axis < 3; ++axis) {
    if (box.min[axis] > box.max[axis]) throw std::runtime_error("Reversed box/quadric bounds");
    center[axis] = std::midpoint(box.min[axis],box.max[axis]);
  }
  auto require = [](bool ok) {
    if (!ok) throw std::runtime_error("Box/quadric exact arithmetic exceeded its range");
  };
  const auto determinant = triple(s.u,s.v,s.w);
  require(bool(determinant));
  if (!esign(*determinant)) throw std::runtime_error("Singular box/quadric frame");
  const auto determinant_square = exact_product(*determinant,*determinant);
  require(bool(determinant_square));
  E base{0}; require(detail::exact::accumulate_scaled(base,*determinant_square,-1));
  const std::array<Vec3,3> frame{s.u,s.v,s.w};
  const int dimensions = s.kind == SurfaceKind::Sphere ? 3 : 2;
  std::array<E,3> centers,origins;
  for (int i = 0; i < dimensions; ++i) {
    const auto origin = triple(s.origin,frame[(i+1)%3],frame[(i+2)%3]);
    auto coordinate = triple(center,frame[(i+1)%3],frame[(i+2)%3]);
    require(origin && coordinate);
    require(detail::exact::accumulate_scaled(*coordinate,*origin,-1));
    origins[i] = *origin; centers[i] = *coordinate;
    const auto square = exact_product(*coordinate,*coordinate);
    require(bool(square)); require(detail::exact::accumulate_scaled(base,*square,-1));
  }
  // For Q(p)=sum(r_i(p)^2)-det^2 and linear homogeneous coordinates r_i,
  // L(p)=sum(2*r_i(c)*r_i(p)-r_i(c)^2)-det^2 is affine and Q(p)>=L(p).
  // Exact positive corner values of L exclude the WHOLE box, not just corners.
  for (int corner = 0; corner < 8; ++corner) {
    Vec3 point;
    for (int axis = 0; axis < 3; ++axis)
      point[axis] = corner & (1 << axis) ? box.max[axis] : box.min[axis];
    E value = base;
    for (int i = 0; i < dimensions; ++i) {
      auto coordinate = triple(point,frame[(i+1)%3],frame[(i+2)%3]);
      require(bool(coordinate)); require(detail::exact::accumulate_scaled(*coordinate,origins[i],-1));
      const auto product = exact_product(centers[i],*coordinate);
      require(bool(product)); require(detail::exact::accumulate_scaled(value,*product,2));
    }
    if (esign(value) <= 0) return false;
  }
  return true;
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return {};
}

static EdgePlaneIntersection intersect_quadratic_line(E a, E b, E c, const Edge &edge)
{
  const auto require = [](bool ok) {
    if (!ok) {
      throw std::runtime_error("Line/quadric root resolution exceeded its range");
    }
  };
  EdgePlaneIntersection result;
  const bool linear = esign(a) == 0;
  const int leading_sign = esign(linear ? b : a);
  if (!leading_sign) {
    result.state = esign(c) ? EdgePlaneState::Separated : EdgePlaneState::Coincident;
    return result;
  }
  // The existing root isolation uses the derivative's sign to distinguish
  // its two branches. A cone can have a negative leading coefficient.
  if (leading_sign < 0) {
    for (E *coefficient : {&a, &b, &c}) {
      for (long double &term : *coefficient) {
        term = -term;
      }
    }
  }
  E discriminant{1};
  if (!linear) {
    const auto bb = exact_product(b, b), ac = exact_product(a, c);
    require(bb && ac);
    discriminant = *bb;
    require(detail::exact::accumulate_scaled(discriminant, *ac, -4));
    if (esign(discriminant) < 0) {
      return result;
    }
  }
  // Exact polynomial signs, with an optional rational midpoint. Scaling by four
  // avoids rounding (lo+hi)/2 in the quadratic substitution.
  auto value = [&](double lo, double hi, bool midpoint, bool derivative) {
    E out;
    if (derivative) {
      require(detail::exact::accumulate_scaled(out,a,lo*(midpoint ? 1.L : 2.L)));
      if (midpoint) require(detail::exact::accumulate_scaled(out,a,hi));
      require(detail::exact::accumulate_scaled(out,b,1));
    }
    else if (!midpoint) {
      E first;
      require(detail::exact::accumulate_scaled(first,a,lo));
      require(detail::exact::accumulate_scaled(first,b,1));
      require(detail::exact::accumulate_scaled(out,first,lo));
      require(detail::exact::accumulate_scaled(out,c,1));
    }
    else {
      E first, second;
      require(detail::exact::accumulate_scaled(first,a,lo));
      require(detail::exact::accumulate_scaled(first,a,hi));
      require(detail::exact::accumulate_scaled(second,first,lo));
      require(detail::exact::accumulate_scaled(second,first,hi));
      out = std::move(second);
      require(detail::exact::accumulate_scaled(out,b,2.L*lo));
      require(detail::exact::accumulate_scaled(out,b,2.L*hi));
      require(detail::exact::accumulate_scaled(out,c,4));
    }
    return esign(out);
  };
  const double low = std::min(edge.start,edge.end), high = std::max(edge.start,edge.end);
  auto root = [&](long double seed, int branch, bool tangent) {
    double candidate = double(seed);
    require(std::isfinite(candidate));
    for (int attempt = 0; attempt < 16; ++attempt) {
      const int at = value(candidate,0,false,tangent);
      if (!at) {
        require(tangent || value(candidate,0,false,true) == branch);
        if (candidate >= low && candidate <= high) result.parameters.push_back(candidate);
        return;
      }
      double lo = std::nextafter(candidate,-INFINITY), hi = std::nextafter(candidate,INFINITY);
      require(std::isfinite(lo) && std::isfinite(hi));
      const int left = value(lo,0,false,tangent), right = value(hi,0,false,tangent);
      const int direction = tangent ? 1 : branch;
      if (left*direction >= 0) { candidate = lo; continue; }
      if (right*direction <= 0) { candidate = hi; continue; }
      if (!tangent) require(value(lo,0,false,true) == branch && value(hi,0,false,true) == branch);
      if (at*direction < 0) lo = candidate; else hi = candidate;
      // lo and hi now bracket this root and are adjacent doubles. The trim
      // endpoints cannot lie strictly between them. Never round an exterior
      // root into the trimmed interval or lose a representable trim endpoint.
      if (high <= lo || low >= hi) return;
      require(low <= lo && high >= hi);
      const int middle = value(lo,hi,true,tangent);
      const double rounded = middle*direction >= 0 ? lo : hi;
      // Boundary-event callers identify native endpoint vertices by parameter
      // equality. A rounded interior root must never impersonate that incidence.
      require(rounded > low && rounded < high);
      result.parameters.push_back(rounded == 0 ? 0.0 : rounded);
      return;
    }
    require(false);
  };
  const long double ae = estimate(a), be = estimate(b), ce = estimate(c);
  if (linear) {
    root(-ce / be, 1, false);
  }
  else if (!esign(discriminant)) {
    root(-be/(2*ae),0,true);
    result.tangent = !result.parameters.empty();
  }
  else {
    const long double d = estimate(discriminant);
    require(d > 0 && std::isfinite(d));
    const long double q = -.5L*(be+std::copysign(std::sqrt(d),be));
    require(q != 0 && std::isfinite(q));
    long double first = q/ae, second = ce/q;
    if (first > second) std::swap(first,second);
    root(first,-1,false); root(second,1,false);
    if (result.parameters.size() == 2) require(result.parameters[0] < result.parameters[1]);
  }
  if (edge.start > edge.end) std::reverse(result.parameters.begin(),result.parameters.end());
  if (!result.parameters.empty()) result.state = EdgePlaneState::Points;
  return result;
}
static bool valid_line_quadric_input(const Curve &line, const Edge &edge, const Surface &s)
{
  auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
  return line.kind == CurveKind::Line &&
         (s.kind == SurfaceKind::Sphere || s.kind == SurfaceKind::Cylinder) &&
         finite(line.origin) && finite(line.u) && finite(s.origin) && finite(s.u) && finite(s.v) &&
         finite(s.w) && line.u != Vec3{} && std::isfinite(edge.start) && std::isfinite(edge.end) &&
         edge.start != edge.end;
}

static std::optional<std::array<E, 3>> line_quadric_coefficients(
    const Curve &line, const Surface &s)
{
  auto require = [](bool ok) { if (!ok) throw std::runtime_error("Line/quadric arithmetic or root resolution exceeded its range"); };
  const auto determinant = triple(s.u,s.v,s.w);
  require(bool(determinant));
  if (!esign(*determinant)) {
    return {};
  }
  E a{0}, b{0}, c{0};
  const std::array<Vec3,3> frame{s.u,s.v,s.w};
  for (int i = 0; i < (s.kind == SurfaceKind::Sphere ? 3 : 2); ++i) {
    auto p = triple(line.origin,frame[(i+1)%3],frame[(i+2)%3]);
    const auto center = triple(s.origin,frame[(i+1)%3],frame[(i+2)%3]);
    const auto q = triple(line.u,frame[(i+1)%3],frame[(i+2)%3]);
    require(p && center && q);
    require(detail::exact::accumulate_scaled(*p,*center,-1));
    const auto aa = exact_product(*q,*q), bb = exact_product(*p,*q), cc = exact_product(*p,*p);
    require(aa && bb && cc);
    require(detail::exact::accumulate_scaled(a,*aa,1) &&
            detail::exact::accumulate_scaled(b,*bb,2) &&
            detail::exact::accumulate_scaled(c,*cc,1));
  }
  const auto squared = exact_product(*determinant,*determinant);
  require(bool(squared)); require(detail::exact::accumulate_scaled(c,*squared,-1));
  return std::array{std::move(a), std::move(b), std::move(c)};
}

std::optional<EdgePlaneIntersection> intersect_line_quadric(
    const Curve &line, const Edge &edge, const Surface &s, std::string *error) try
{
  if (!valid_line_quadric_input(line, edge, s)) {
    if (error) *error = "Invalid native line/quadric geometry or trim";
    return {};
  }
  auto polynomial = line_quadric_coefficients(line, s);
  if (!polynomial) {
    if (error) *error = "Singular native quadric frame";
    return {};
  }
  auto &[a, b, c] = *polynomial;
  return intersect_quadratic_line(std::move(a), std::move(b), std::move(c), edge);
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return EdgePlaneIntersection{EdgePlaneState::Uncertain,{},false};
}

std::optional<detail::LineQuadricTangency> detail::line_quadric_tangency(
    const Curve &line, const Edge &trim, const Surface &support, const Surface *plane)
try {
  using namespace exact;
  if (!valid_line_quadric_input(line, trim, support) ||
      (plane && plane->kind != SurfaceKind::Plane))
  {
    return {};
  }
  const auto polynomial = line_quadric_coefficients(line, support);
  if (!polynomial) {
    return {};
  }
  const auto &[a, b, c] = *polynomial;
  const auto roots = intersect_quadratic_line(a, b, c, trim);
  if (!roots.tangent || roots.parameters.size() != 1) {
    return {};
  }
  E numerator, denominator;
  if (!accumulate_scaled(numerator, b, -1) || !accumulate_scaled(denominator, a, 2)) {
    return {};
  }
  if (plane) {
    const auto intercept = line_plane_value(*plane, line, 0);
    Surface directions = *plane;
    directions.origin = {};
    const auto slope = line_plane_value(directions, {0, CurveKind::Line, line.u}, 0);
    auto zero = intercept ? exact_product(*intercept, denominator) : std::nullopt;
    const auto adjustment = slope ? exact_product(*slope, numerator) : std::nullopt;
    if (!zero || !adjustment || !accumulate_scaled(*zero, *adjustment, 1) || esign(*zero)) {
      return {};
    }
  }
  Vec3 point;
  for (int axis = 0; axis < 3; ++axis) {
    E coordinate;
    if (!accumulate_scaled(coordinate, denominator, line.origin[axis]) ||
        !accumulate_scaled(coordinate, numerator, line.u[axis]))
    {
      return {};
    }
    const auto value = rounded_ratio(coordinate, denominator);
    if (!value) {
      return {};
    }
    point[axis] = *value;
  }
  return LineQuadricTangency{roots.parameters.front(), point};
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<EdgePlaneIntersection> intersect_line_cone(const Curve &line,
                                                        const Edge &edge,
                                                        const Curve &carrier,
                                                        Vec3 apex,
                                                        std::string *error) try
{
  if (line.kind != CurveKind::Line || line.u == Vec3{} || !std::isfinite(edge.start) ||
      !std::isfinite(edge.end) || edge.start == edge.end || !invertible_cone_carrier(carrier, apex))
  {
    if (error) *error = "Invalid native line/cone geometry or trim";
    return {};
  }
  const auto p = cone_coordinates(carrier, apex, line.origin, false);
  const auto d = cone_coordinates(carrier, apex, line.u, true);
  if (!p || !d) {
    throw std::runtime_error("Line/cone coordinate arithmetic exceeded its range");
  }
  auto a = cone_form(*d, *d), c = cone_form(*p, *p);
  const auto mixed = cone_form(*p, *d);
  E b{0};
  if (!a || !c || !mixed || !detail::exact::accumulate_scaled(b, *mixed, 2)) {
    throw std::runtime_error("Line/cone polynomial arithmetic exceeded its range");
  }
  return intersect_quadratic_line(std::move(*a), std::move(b), std::move(*c), edge);
}
catch (const std::exception &failure) {
  if (error) *error = failure.what();
  return EdgePlaneIntersection{EdgePlaneState::Uncertain, {}, false};
}

bool curve_on_quadric(const Curve &c, const Edge &e, const Surface &s, double tolerance)
{
  if ((s.kind != SurfaceKind::Sphere && s.kind != SurfaceKind::Cylinder) ||
      !std::isfinite(tolerance) || tolerance <= 0 || !std::isfinite(e.start) ||
      !std::isfinite(e.end) || e.start == e.end)
    return false;
  const V u = vector(s.u), v = vector(s.v), w = vector(s.w);
  const V vw = cross_long(v,w), wu = cross_long(w,u), uv = cross_long(u,v);
  const long double det = dot_long(u,vw);
  if (!std::isfinite(det) || det == 0)
    return false;
  auto direction = [&](V p) -> V {
    return {dot_long(p,vw)/det,dot_long(p,wu)/det,dot_long(p,uv)/det};
  };
  auto point = [&](Vec3 p) { return direction(subtract(vector(p),vector(s.origin))); };
  const int dimensions = s.kind == SurfaceKind::Sphere ? 3 : 2;
  auto squared_dot = [&](V a, V b) {
    long double value = 0;
    for (int i = 0; i < dimensions; ++i) value += a[i]*b[i];
    return value;
  };
  if (c.kind == CurveKind::BSpline) {
    if (!c.spline || c.spline->degree > 32 || !validate_spline(*c.spline))
      return false;
    const auto &spline = *c.spline;
    const size_t p = size_t(spline.degree);
    const double first = spline.knots[p], last = spline.knots[spline.poles.size()];
    if (std::min(e.start,e.end) < first || std::max(e.start,e.end) > last)
      return false;
    // Convert clamped spans to rational Bezier form by exact knot insertion.
    // Unclamped ends need a separate extraction policy and remain unresolved.
    for (size_t i = 0; i <= p; ++i)
      if (spline.knots[i] != first || spline.knots[spline.knots.size()-1-i] != last)
        return false;
    using H = std::array<long double,4>;
    std::vector<H> poles;
    std::vector<double> knots = spline.knots;
    const long double weight_scale = *std::max_element(spline.weights.begin(),spline.weights.end());
    if (spline.poles.size() > 131072)
      return false;
    for (size_t i = 0; i < spline.poles.size(); ++i) {
      const V q = point(spline.poles[i]);
      const long double weight = spline.weights[i]/weight_scale;
      poles.push_back({q[0]*weight,q[1]*weight,q[2]*weight,weight});
    }
    std::vector<std::pair<double,size_t>> insertions;
    for (size_t i = p+1; i < spline.poles.size();) {
      size_t j = i+1;
      while (j < spline.poles.size() && knots[j] == knots[i]) ++j;
      insertions.push_back({knots[i],p-(j-i)});
      i = j;
    }
    size_t work = 0;
    for (auto [parameter,count] : insertions) {
      while (count--) {
        if (poles.size() > 131072 || poles.size() > 4194304-work)
          return false;
        work += poles.size();
        const size_t k = size_t(std::upper_bound(knots.begin(),knots.end(),parameter)-knots.begin()-1);
        const size_t multiplicity = size_t(std::count(knots.begin(),knots.end(),parameter));
        std::vector<H> refined(poles.size()+1);
        for (size_t i = 0; i <= k-p; ++i) refined[i] = poles[i];
        for (size_t i = k-multiplicity; i < poles.size(); ++i) refined[i+1] = poles[i];
        for (size_t i = k-p+1; i <= k-multiplicity; ++i) {
          const long double alpha = ((long double)parameter-knots[i])/
                                    ((long double)knots[i+p]-knots[i]);
          if (!(alpha >= 0 && alpha <= 1)) return false;
          for (size_t axis = 0; axis < 4; ++axis)
            refined[i][axis] = (1-alpha)*poles[i-1][axis]+alpha*poles[i][axis];
        }
        knots.insert(knots.begin()+k+1,parameter);
        poles = std::move(refined);
      }
    }
    auto binomial = [](size_t n, size_t k) {
      long double value = 1;
      for (size_t i = 1; i <= k; ++i) value = value*(n+1-i)/i;
      return value;
    };
    std::vector<long double> combinations(p+1), products(2*p+1);
    for (size_t i = 0; i <= p; ++i) combinations[i] = binomial(p,i);
    for (size_t i = 0; i <= 2*p; ++i) products[i] = binomial(2*p,i);
    // Products of degree-p Bernstein functions have known positive degree-2p
    // coefficients. Their residual control hull bounds the entire rational span.
    for (size_t start = 0; start+p < poles.size(); start += p) {
      std::vector<long double> residual(2*p+1,0);
      long double min_weight = poles[start][3], magnitude = 0;
      for (size_t i = 0; i <= p; ++i) {
        min_weight = std::min(min_weight,poles[start+i][3]);
        for (size_t j = 0; j <= p; ++j) {
          const H &a = poles[start+i], &b = poles[start+j];
          const long double factor = combinations[i]*combinations[j]/products[i+j];
          for (int axis = 0; axis <= dimensions; ++axis) {
            const long double product = factor*(axis == dimensions ? a[3]*b[3] : a[axis]*b[axis]);
            residual[i+j] += axis == dimensions ? -product : product;
            magnitude += std::abs(product);
          }
        }
      }
      long double bound = 0;
      for (long double r : residual) bound = std::max(bound,std::abs(r));
      bound += (256+work)*std::numeric_limits<long double>::epsilon()*magnitude;
      const long double allowed = tolerance*min_weight*min_weight;
      if (!std::isfinite(bound) || !std::isfinite(allowed) || allowed <= 0 || bound > allowed)
        return false;
    }
    return true;
  }
  if (c.kind == CurveKind::Conic) {
    const V p = point(c.origin), a = direction(vector(c.u)), b = direction(vector(c.v));
    // Squaring p + a*cos(t) + b*sin(t) gives only these five Fourier terms.
    const std::array<long double,5> terms{
        squared_dot(p,p)+(squared_dot(a,a)+squared_dot(b,b))/2-1,
        2*squared_dot(p,a),2*squared_dot(p,b),
        (squared_dot(a,a)-squared_dot(b,b))/2,squared_dot(a,b)};
    long double bound = 0;
    for (long double term : terms) bound += std::abs(term);
    bound += 256*std::numeric_limits<long double>::epsilon()*
             (squared_dot(p,p)+squared_dot(a,a)+squared_dot(b,b)+1);
    return std::isfinite(bound) && bound <= tolerance;
  }
  // Homogeneous coordinates: sum(X_i(t)^2) - W(t)^2. Normalize the
  // parameter interval to [-1,1], so the absolute coefficient sum bounds it.
  std::array<V,4> coordinates{};
  std::array<long double,4> weights{1,0,0,0};
  int degree;
  long double minimum_weight = 1;
  if (c.kind == CurveKind::Line || c.kind == CurveKind::Cubic) {
    degree = c.kind == CurveKind::Line ? 1 : 3;
    coordinates[0] = point(c.origin);
    coordinates[1] = direction(vector(c.u));
    if (degree == 3) {
      coordinates[2] = direction(vector(c.v));
      coordinates[3] = direction(vector(c.w));
    }
  }
  else if (c.kind == CurveKind::RationalQuadratic) {
    if (std::min(e.start,e.end) < 0 || std::max(e.start,e.end) > 1 ||
        !(c.w.x > 0 && c.w.y > 0 && c.w.z > 0))
      return false;
    degree = 2;
    // Common weight scaling does not change a rational curve. Normalize first
    // to avoid squaring large weights in the homogeneous residual.
    const long double scale = std::max({c.w.x,c.w.y,c.w.z});
    const std::array<long double,3> ws{c.w.x/scale,c.w.y/scale,c.w.z/scale};
    minimum_weight = std::min({ws[0],ws[1],ws[2]});
    const std::array<V,3> poles{point(c.origin),point(c.u),point(c.v)};
    weights = {ws[0],2*(ws[1]-ws[0]),ws[0]-2*ws[1]+ws[2],0};
    for (int i = 0; i < 3; ++i) {
      coordinates[0][i] = poles[0][i]*ws[0];
      coordinates[1][i] = 2*(poles[1][i]*ws[1]-poles[0][i]*ws[0]);
      coordinates[2][i] = poles[0][i]*ws[0]-2*poles[1][i]*ws[1]+poles[2][i]*ws[2];
    }
  }
  else return false;
  const long double middle = ((long double)e.start+e.end)/2;
  const long double half = ((long double)e.end-e.start)/2;
  auto normalize = [&](const std::array<long double,4> &p) {
    std::array<long double,4> result{};
    result[0] = p[degree];
    for (int d = degree-1, count = 0; d >= 0; --d, ++count) {
      std::array<long double,4> next{};
      for (int j = 0; j <= count; ++j) {
        next[j] += middle*result[j];
        next[j+1] += half*result[j];
      }
      next[0] += p[d];
      result = next;
    }
    return result;
  };
  std::array<long double,7> residual{};
  long double magnitude = 0;
  for (int axis = 0; axis <= dimensions; ++axis) {
    std::array<long double,4> p = weights;
    if (axis < dimensions)
      for (int i = 0; i <= degree; ++i) p[i] = coordinates[i][axis];
    p = normalize(p);
    for (int i = 0; i <= degree; ++i)
      for (int j = 0; j <= degree; ++j) {
        const long double product = p[i]*p[j];
        residual[i+j] += axis == dimensions ? -product : product;
        magnitude += std::abs(product);
      }
  }
  long double bound = 0;
  for (long double term : residual) bound += std::abs(term);
  // Allow for coefficient arithmetic by adding a conservative operation allowance.
  // This is a numerical validation bound, not an exact arithmetic certificate.
  bound += 256*std::numeric_limits<long double>::epsilon()*magnitude;
  const long double allowed = tolerance*minimum_weight*minimum_weight;
  return std::isfinite(bound) && std::isfinite(allowed) && allowed > 0 && bound <= allowed;
}
}  // namespace blender::solid
