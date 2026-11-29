/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "SOL_quadric.hh"
#include "SOL_spline.hh"
#include "exact_predicates.hh"
#include "native_endpoint_jet.hh"
#include "quadric_factor.hh"
#include "spline_identity.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <stdexcept>

namespace blender::solid {
namespace {
struct Failure : std::runtime_error { using std::runtime_error::runtime_error; };
struct LimitFailure : Failure { using Failure::Failure; };
struct RootPrecisionFailure : Failure { using Failure::Failure; };
struct I {
  long double lo,hi;
  I(long double v = 0) : lo(v),hi(v) {}
  I(long double a,long double b) : lo(a),hi(b) {}
};
constexpr long double inf = std::numeric_limits<long double>::infinity();
I outward(long double a,long double b)
{
  if (!std::isfinite(a) || !std::isfinite(b) || a > b) throw Failure("Conic arithmetic exceeded range");
  return {std::nextafter(a,-inf),std::nextafter(b,inf)};
}
I operator+(I a,I b) { return outward(a.lo+b.lo,a.hi+b.hi); }
I operator-(I a,I b) { return outward(a.lo-b.hi,a.hi-b.lo); }
I operator*(I a,I b)
{
  const long double p[]{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
  return outward(*std::min_element(p,p+4),*std::max_element(p,p+4));
}
I operator/(I a,I b)
{
  if (b.lo <= 0 && b.hi >= 0) throw Failure("Unresolved conic inverse frame");
  return a*outward(1/b.hi,1/b.lo);
}
I square(I a)
{
  return outward(a.lo <= 0 && a.hi >= 0 ? 0 : std::min(a.lo*a.lo,a.hi*a.hi),
                 std::max(a.lo*a.lo,a.hi*a.hi));
}
int sign(I a) { return a.lo > 0 ? 1 : a.hi < 0 ? -1 : 0; }
long double middle(I a) { return a.lo/2+a.hi/2; }
double norm(Vec3 p) { return std::hypot(p.x,p.y,p.z); }
bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
I dot_i(Vec3 a,Vec3 b) { return I(a.x)*I(b.x)+I(a.y)*I(b.y)+I(a.z)*I(b.z); }
I dot_delta(Vec3 a,Vec3 b,Vec3 axis)
{
  return (I(a.x)-I(b.x))*I(axis.x)+(I(a.y)-I(b.y))*I(axis.y)+
         (I(a.z)-I(b.z))*I(axis.z);
}
I trig(I t,bool cosine)
{
  // Numerical enclosures under the same platform-libm assumptions as the native
  // correspondence code. Include extrema explicitly, not by angular sampling.
  constexpr long double pi = std::numbers::pi_v<long double>;
  const long double x = cosine ? std::cos(t.lo) : std::sin(t.lo);
  const long double y = cosine ? std::cos(t.hi) : std::sin(t.hi);
  long double low = std::min(x,y), high = std::max(x,y);
  const long double base = cosine ? 0 : pi/2;
  if (std::ceil((t.lo-base)/(2*pi)) <= std::floor((t.hi-base)/(2*pi))) high = 1;
  if (std::ceil((t.lo-base-pi)/(2*pi)) <= std::floor((t.hi-base-pi)/(2*pi))) low = -1;
  constexpr long double allowance = 64*std::numeric_limits<long double>::epsilon();
  return outward(low-allowance,high+allowance);
}
struct Projection {
  I x0,xc,xs,y0,yc,ys;
  std::pair<I,I> coordinates(I t) const {
    const I c = trig(t,true), s = trig(t,false);
    return {x0+xc*c+xs*s,y0+yc*c+ys*s};
  }
  I value(I t) const {
    const auto [x,y] = coordinates(t); return square(x)+square(y)-I(1);
  }
  I derivative(I t) const {
    const I c = trig(t,true), s = trig(t,false);
    const auto [x,y] = coordinates(t);
    return I(2)*(x*(xs*c-xc*s)+y*(ys*c-yc*s));
  }
};
Projection project(const Curve &a,const Curve &b)
{
  const I uu = dot_i(b.u,b.u), uv = dot_i(b.u,b.v), vv = dot_i(b.v,b.v);
  const I det = uu*vv-square(uv);
  if (!(det.lo > 4096*std::numeric_limits<double>::epsilon()*uu.hi*vv.hi))
    throw Failure("Ill-conditioned elliptic frame");
  auto pair = [&](I du,I dv) { return std::pair{(du*vv-dv*uv)/det,(dv*uu-du*uv)/det}; };
  const auto [x0,y0] = pair(dot_delta(a.origin,b.origin,b.u),dot_delta(a.origin,b.origin,b.v));
  const auto [xc,yc] = pair(dot_i(a.u,b.u),dot_i(a.u,b.v));
  const auto [xs,ys] = pair(dot_i(a.v,b.u),dot_i(a.v,b.v));
  return {x0,xc,xs,y0,yc,ys};
}
bool valid_curve(const Curve &c,const Edge &e)
{
  return c.kind == CurveKind::Conic && finite(c.origin) && finite(c.u) && finite(c.v) &&
      std::isfinite(e.start) && std::isfinite(e.end) && e.start != e.end &&
      std::abs(e.end-e.start) <= 2*std::numbers::pi &&
      std::max(std::abs(e.start),std::abs(e.end)) <= 1000000;
}
void check_plane(const Curve &c,const Surface &plane)
{
  for (Vec3 direction : {c.u,c.v}) {
    Curve line; line.kind = CurveKind::Line; line.origin = c.origin; line.u = direction;
    for (double t : {0.,1.}) {
      const auto s = detail::exact::line_plane_sign(plane,line,t);
      if (!s || *s) throw Failure("Conics lack exact shared-plane incidence");
    }
  }
}
struct RootBracket { long double lo,hi; };
using QuadricPolynomial = std::array<I, 6>;

struct ExactQuadricPolynomial {
  std::array<detail::exact::Expansion, 6> coefficients;
  detail::exact::Expansion determinant;
};

template<typename Visit>
ExactQuadricPolynomial exact_quadric_equation(const Curve &curve,
                                              const Surface &surface,
                                              Visit &&visit,
                                              const std::array<detail::exact::Expansion, 3>
                                                  *origin_offset = nullptr)
{
  using namespace detail::exact;
  // Before division by the frame determinant, accumulate the coefficients of
  // 1, cos(t), sin(t), cos(t)^2, cos(t)*sin(t), sin(t)^2. Close to a tangent
  // root this preserves cancellations in the constant term of the equation.
  std::array<Expansion, 6> polynomial;
  Expansion determinant;
  const std::array axes{surface.u, surface.v, surface.w};
  const auto add_scaled = [&](Expansion &sum, const Expansion &factor, long double scale) {
    visit();
    if (!accumulate_scaled(sum, factor, scale)) {
      throw Failure("Expanded conic coefficient exceeds the exact range");
    }
  };
  const auto add_product = [&](Expansion &sum,
                               const Expansion &first,
                               const Expansion &second,
                               long double scale) {
    Expansion product;
    for (long double factor : second) {
      add_scaled(product, first, factor);
    }
    add_scaled(sum, product, scale);
  };
  const int dimensions = surface.kind == SurfaceKind::Cylinder ? 2 : 3;
  for (int i = 0; i < dimensions; ++i) {
    const Vec3 a = axes[(i + 1) % 3], b = axes[(i + 2) % 3];
    std::array<Expansion, 3> coordinate;
    for (int axis = 0; axis < 3; ++axis) {
      const int j = (axis + 1) % 3, k = (axis + 2) % 3;
      const auto cofactor = product_sum({{a[j], b[k]}, {-a[k], b[j]}});
      if (!cofactor) {
        throw Failure("Expanded conic cofactor exceeds the exact range");
      }
      if (i == 0) {
        add_scaled(determinant, *cofactor, axes[0][axis]);
      }
      add_scaled(coordinate[0], *cofactor, curve.origin[axis]);
      add_scaled(coordinate[0], *cofactor, -surface.origin[axis]);
      if (origin_offset) {
        add_product(coordinate[0], *cofactor, (*origin_offset)[axis], 1);
      }
      add_scaled(coordinate[1], *cofactor, curve.u[axis]);
      add_scaled(coordinate[2], *cofactor, curve.v[axis]);
    }
    add_product(polynomial[0], coordinate[0], coordinate[0], 1);
    add_product(polynomial[1], coordinate[0], coordinate[1], 2);
    add_product(polynomial[2], coordinate[0], coordinate[2], 2);
    add_product(polynomial[3], coordinate[1], coordinate[1], 1);
    add_product(polynomial[4], coordinate[1], coordinate[2], 2);
    add_product(polynomial[5], coordinate[2], coordinate[2], 1);
  }
  add_product(polynomial[0], determinant, determinant, -1);
  return {std::move(polynomial), std::move(determinant)};
}

template<typename Visit>
QuadricPolynomial expanded_quadric_equation(const Curve &curve, const Surface &surface,
                                           Visit &&visit)
{
  const auto [polynomial, determinant] = exact_quadric_equation(curve, surface, visit);
  const auto enclose = [](const detail::exact::Expansion &terms) {
    I result;
    for (long double term : terms) {
      result = result + I(term);
    }
    return result;
  };
  const I denominator = square(enclose(determinant));
  QuadricPolynomial coefficients;
  for (size_t i = 0; i < polynomial.size(); ++i) {
    coefficients[i] = enclose(polynomial[i]) / denominator;
  }
  return coefficients;
}

struct QuadricProjection {
  // Each local coordinate is constant + cosine*cos(t) + sine*sin(t).
  std::array<std::array<I,3>,3> coefficients;
  int dimensions;
  std::optional<QuadricPolynomial> polynomial;
  I value(I t) const {
    const I c = trig(t,true),s = trig(t,false); I result(-1);
    for (int i = 0; i < dimensions; ++i) {
      const auto &a = coefficients[i]; result = result+square(a[0]+a[1]*c+a[2]*s);
    }
    if (polynomial) {
      const auto &p = *polynomial;
      const I expanded =
          p[0] + p[1] * c + p[2] * s + p[3] * square(c) + p[4] * c * s + p[5] * square(s);
      result = {std::max(result.lo, expanded.lo), std::min(result.hi, expanded.hi)};
      if (result.lo > result.hi) {
        throw Failure("Conic equation enclosures disagree");
      }
    }
    return result;
  }
  I derivative(I t) const {
    const I c = trig(t,true),s = trig(t,false); I result;
    for (int i = 0; i < dimensions; ++i) {
      const auto &a = coefficients[i];
      result = result+I(2)*(a[0]+a[1]*c+a[2]*s)*(a[2]*c-a[1]*s);
    }
    return result;
  }
};
QuadricProjection project_quadric(
    const Curve &c, const Surface &s,
    const std::array<detail::exact::Expansion, 3> *translation = nullptr)
{
  auto cross_i = [](Vec3 a,Vec3 b) {
    return std::array<I,3>{I(a.y)*I(b.z)-I(a.z)*I(b.y),
        I(a.z)*I(b.x)-I(a.x)*I(b.z),I(a.x)*I(b.y)-I(a.y)*I(b.x)};
  };
  const std::array axes{cross_i(s.v,s.w),cross_i(s.w,s.u),cross_i(s.u,s.v)};
  const I det = I(s.u.x)*axes[0][0]+I(s.u.y)*axes[0][1]+I(s.u.z)*axes[0][2];
  if (!sign(det)) throw Failure("Ill-conditioned quadric frame");
  QuadricProjection result; result.dimensions = s.kind == SurfaceKind::Cylinder ? 2 : 3;
  for (int i = 0; i < result.dimensions; ++i) {
    I origin,direction,other,displacement;
    for (int j = 0; j < 3; ++j) {
      origin = origin+(I(c.origin[j])-I(s.origin[j]))*axes[i][j];
      direction = direction+I(c.u[j])*axes[i][j]; other = other+I(c.v[j])*axes[i][j];
      if (translation) {
        for (const long double term : (*translation)[j]) {
          displacement = displacement + I(term) * axes[i][j];
        }
      }
    }
    if (translation) {
      origin = origin + I(0, 1) * displacement;
    }
    result.coefficients[i] = {origin/det,direction/det,other/det};
  }
  return result;
}
template<typename P,typename Options,typename Visit,typename Endpoint>
std::vector<RootBracket> isolate_conic_roots(
    const Curve &a,const Edge &ea,const P &p,const Options &options,Visit &&visit,Endpoint &&endpoint,
    double speed_override = 0)
{
    auto value = [&](long double t) { visit(); return p.value(I(t)); };
    const double speed = speed_override > 0 ? speed_override : norm(a.u)+norm(a.v);
    if (!std::isfinite(speed) || !(speed > 0)) throw Failure("Conic speed exceeds numeric range");
    // Shared native vertices must also satisfy the source validator's ULP-scale
    // endpoint agreement, even when the caller asks for a looser world tolerance.
    const double root_resolution = std::min(options.distance_tolerance/8,
        8*std::numeric_limits<double>::epsilon()*std::max({1.,norm(a.origin),norm(a.u),norm(a.v)}));
    std::vector<RootBracket> pending{{std::min(ea.start,ea.end),std::max(ea.start,ea.end)}};
    std::vector<RootBracket> brackets;
    while (!pending.empty()) {
      visit(); const RootBracket n = pending.back(); pending.pop_back();
      if (sign(p.value({n.lo,n.hi}))) continue;
      if (sign(p.derivative({n.lo,n.hi}))) {
        const int left = sign(value(n.lo)), right = sign(value(n.hi));
        if ((!left && right && endpoint(n.lo)) || (!right && left && endpoint(n.hi))) {
          if (brackets.size() == options.max_roots) throw LimitFailure("Conic root budget exceeded");
          const long double root = !left ? n.lo : n.hi;
          brackets.push_back({root,root}); continue;
        }
        if (!left || !right) throw Failure("Conic root touches an unresolved angular boundary");
        if (left == right) continue;
        RootBracket root = n;
        while ((root.hi-root.lo)*speed > root_resolution) {
          visit();
          const long double width = root.hi-root.lo;
          long double previous = root.lo; int previous_sign = sign(value(previous));
          bool narrowed = false;
          for (int k = 1; k <= 4; ++k) {
            const long double t = k == 4 ? root.hi : root.lo+width*k/4;
            const int s = sign(value(t));
            if (!s) continue;
            if (s != previous_sign) {
              if (!(t-previous < width*.9L))
                throw RootPrecisionFailure("Conic root cannot be refined at available precision");
              root = {previous,t}; narrowed = true; break;
            }
            previous = t; previous_sign = s;
          }
          if (!narrowed) throw Failure("Conic root lost its isolating bracket");
        }
        if (brackets.size() == options.max_roots) throw LimitFailure("Conic root budget exceeded");
        brackets.push_back(root); continue;
      }
      // Split only at a checked non-root. A root lying on a binary subdivision
      // boundary must not be dropped or reported twice.
      bool split = false;
      for (long double fraction : {.5L,.375L,.625L,.25L,.75L}) {
        const long double t = n.lo+(n.hi-n.lo)*fraction;
        if (t > n.lo && t < n.hi && sign(value(t))) {
          if ((n.hi-n.lo)*speed <= options.distance_tolerance/8)
            throw Failure("Tangent or unresolved nearby conic roots");
          pending.push_back({t,n.hi}); pending.push_back({n.lo,t}); split = true; break;
        }
      }
      if (!split) throw Failure("Coincident or unresolved conic interval");
    }
    std::sort(brackets.begin(),brackets.end(),[](auto x,auto y) { return x.lo < y.lo; });
    return brackets;
}
struct RationalProjection {
  std::array<std::array<I,4>,3> coordinates;
  std::array<I,4> weights;
  int dimensions,degree = 2;
  I parameter_origin,parameter_span{1};
  bool unit_parameter = true;
  I normalized(I t) const { return unit_parameter ? t : (t-parameter_origin)/parameter_span; }
  static I value(const std::array<I,4> &a,I t,int degree = 2) {
    const I s = I(1)-t;
    if (degree == 2) return s*(s*a[0]+t*a[1])+t*(s*a[1]+t*a[2]);
    auto values = a;
    for (int r = 1; r <= degree; ++r)
      for (int j = 0; j <= degree-r; ++j) values[j] = s*values[j]+t*values[j+1];
    return values[0];
  }
  static I derivative(const std::array<I,4> &a,I t,int degree = 2) {
    if (degree == 2) return I(2)*((I(1)-t)*(a[1]-a[0])+t*(a[2]-a[1]));
    std::array<I,4> differences;
    for (int j = 0; j < degree; ++j) differences[j] = I(degree)*(a[j+1]-a[j]);
    return value(differences,t,degree-1);
  }
  I value(I t) const {
    t = normalized(t);
    I result = I(-1)*square(value(weights,t,degree));
    for (int i = 0; i < dimensions; ++i) result = result+square(value(coordinates[i],t,degree));
    return result;
  }
  I derivative(I t) const {
    t = normalized(t);
    I result = I(-2)*value(weights,t,degree)*derivative(weights,t,degree);
    for (int i = 0; i < dimensions; ++i)
      result = result+I(2)*value(coordinates[i],t,degree)*derivative(coordinates[i],t,degree);
    return unit_parameter ? result : result/parameter_span;
  }
};
struct SplineQuadricSpan {
  RationalProjection projection;
  std::array<std::array<I,4>,3> world;
  Curve scale;
  double speed;
};
template<typename Visit>
bool spline_parameter_on_quadric(const RationalBSplineCurve &s,size_t span,double t,
    const Surface &support,Visit &&visit)
{
  using E = detail::exact::Expansion;
  auto require = [](bool ok) { if (!ok) throw Failure("Spline parameter predicate exceeded exact arithmetic range"); };
  auto add = [&](const E &a,const E &b,long double factor = 1) {
    visit(); E result = a; require(detail::exact::accumulate_scaled(result,b,factor)); return result;
  };
  auto product = [&](const E &a,const E &b) {
    E result{0};
    for (long double factor : b) { visit(); require(detail::exact::accumulate_scaled(result,a,factor)); }
    return result;
  };
  const auto h = detail::exact_spline_homogeneous(s,span,t,visit);
  const std::array frame{support.u,support.v,support.w};
  std::array<std::array<E,3>,3> cofactors;
  for (int row = 0; row < 3; ++row) for (int axis = 0; axis < 3; ++axis) {
    visit(); const int j = (axis+1)%3,k = (axis+2)%3;
    const Vec3 a = frame[(row+1)%3],b = frame[(row+2)%3];
    const auto value = detail::exact::product_sum({{a[j],b[k]},{-a[k],b[j]}});
    require(bool(value)); cofactors[row][axis] = *value;
  }
  E determinant{0};
  for (int axis = 0; axis < 3; ++axis)
    determinant = add(determinant,product(cofactors[0][axis],E{support.u[axis]}));
  require(determinant.back() != 0);
  std::array<E,3> shifted;
  for (int axis = 0; axis < 3; ++axis)
    shifted[axis] = add(h[axis],product(h[3],E{support.origin[axis]}),-1);
  E residual{0};
  for (int row = 0; row < (support.kind == SurfaceKind::Sphere ? 3 : 2); ++row) {
    E coordinate{0};
    for (int axis = 0; axis < 3; ++axis) coordinate = add(coordinate,product(shifted[axis],cofactors[row][axis]));
    residual = add(residual,product(coordinate,coordinate));
  }
  const E weight = product(determinant,h[3]);
  residual = add(residual,product(weight,weight),-1);
  return residual.back() == 0;
}
template<typename Visit>
SplineQuadricSpan spline_span(const RationalBSplineCurve &s,size_t span,
    const Surface &support,Visit &&visit)
{
  const size_t degree = size_t(s.degree);
  const double a = s.knots[span],b = s.knots[span+1];
  double weight_scale = 0;
  for (size_t j = 0; j <= degree; ++j) weight_scale = std::max(weight_scale,s.weights[span-degree+j]);
  // Homogeneous de Boor, retaining Bernstein coefficients for three local,
  // three world coordinates and weight. No rounded Bezier control net is stored.
  std::array<std::array<std::array<I,4>,7>,4> values;
  for (size_t j = 0; j <= degree; ++j) {
    visit(); const size_t i = span-degree+j;
    const I w = I(s.weights[i])/I(weight_scale);
    Curve point; point.origin = s.poles[i]; const auto q = project_quadric(point,support);
    for (int axis = 0; axis < 3; ++axis) {
      values[j][axis][0] = axis < q.dimensions ? q.coefficients[axis][0]*w : I(0);
      values[j][axis+3][0] = I(s.poles[i][axis])*w;
    }
    values[j][6][0] = w;
  }
  auto mix = [](I x,I y,I fraction) { return (I(1)-fraction)*x+fraction*y; };
  for (size_t r = 1; r <= degree; ++r) for (size_t j = degree; j >= r; --j) {
    const size_t i = span-degree+j;
    const I denominator = I(s.knots[i+degree-r+1])-I(s.knots[i]);
    const I alpha0 = (I(a)-I(s.knots[i]))/denominator;
    const I alpha1 = (I(b)-I(s.knots[i]))/denominator;
    for (int component = 0; component < 7; ++component) {
      std::array<I,4> next;
      for (size_t k = 0; k <= r; ++k) {
        visit(); I first,last;
        if (k < r) first = mix(values[j-1][component][k],values[j][component][k],alpha0);
        if (k > 0) last = mix(values[j-1][component][k-1],values[j][component][k-1],alpha1);
        next[k] = !k ? first : k == r ? last : mix(first,last,I(k)/I(r));
      }
      values[j][component] = next;
    }
  }
  SplineQuadricSpan result; auto &p = result.projection;
  p.degree = int(degree);
  p.dimensions = support.kind == SurfaceKind::Cylinder ? 2 : 3;
  p.unit_parameter = a == 0 && b == 1; p.parameter_origin = I(a);
  p.parameter_span = p.unit_parameter ? I(1) : I(b)-I(a);
  p.weights = values[degree][6];
  long double smallest = inf,largest = 0;
  for (size_t j = 0; j <= degree; ++j) {
    const I w = p.weights[j];
    if (!(w.lo > 0)) throw Failure("B-spline span weight enclosure is unresolved");
    smallest = std::min(smallest,w.lo); largest = std::max(largest,w.hi);
  }
  I diameter;
  for (int axis = 0; axis < 3; ++axis) {
    p.coordinates[axis] = values[degree][axis]; result.world[axis] = values[degree][axis+3];
    long double low = inf,high = -inf;
    for (size_t j = 0; j <= degree; ++j) {
      const I point = result.world[axis][j]/p.weights[j];
      low = std::min(low,point.lo); high = std::max(high,point.hi);
    }
    diameter = diameter+(I(high)-I(low));
  }
  const I bound = I(2*degree)*(I(largest)/I(smallest))*diameter/p.parameter_span;
  result.speed = std::nextafter(double(bound.hi),INFINITY);
  if (!(result.speed > 0) || !std::isfinite(result.speed)) throw Failure("B-spline span speed is unresolved");
  Vec3 scale = s.poles[span-degree];
  for (size_t j = 1; j <= degree; ++j)
    if (norm(s.poles[span-degree+j]) > norm(scale)) scale = s.poles[span-degree+j];
  result.scale = {0,CurveKind::RationalQuadratic,scale,scale,scale,{1,1,1}};
  return result;
}
}
std::optional<ConicConicIntersection> intersect_coplanar_conics(
    const Curve &a,const Edge &ea,const Curve &b,const Edge &eb,
    const Surface &plane,ConicConicOptions options,std::string *error)
{
  auto invalid = [&](const char *message) -> std::optional<ConicConicIntersection> {
    if (error) *error = message;
    return {};
  };
  if (!valid_curve(a,ea) || !valid_curve(b,eb) || plane.kind != SurfaceKind::Plane ||
      !finite(plane.origin) || !finite(plane.u) || !finite(plane.v) ||
      !(norm(plane.u) > 0) || !(norm(plane.v) > 0) ||
      !finite(plane.u/norm(plane.u)) || !finite(plane.v/norm(plane.v)) ||
      !(norm(cross(plane.u/norm(plane.u),plane.v/norm(plane.v))) > 0) ||
      !(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
      !options.max_visits || options.max_visits > 1048576 ||
      !options.max_roots || options.max_roots > 4)
    return invalid("Invalid bounded coplanar Conic request");
  ConicConicIntersection result;
  try {
    check_plane(a,plane); check_plane(b,plane);
    const Projection p = project(a,b);
    // Check both frames, including the one whose angular interval is searched.
    (void)project(a,a);
    auto visit = [&]() {
      if (result.visited == options.max_visits) throw Failure("Conic intersection visit budget exceeded");
      ++result.visited;
    };
    const auto brackets = isolate_conic_roots(a,ea,p,options,visit,[](long double) { return false; });
    const double bl = std::min(eb.start,eb.end), bh = std::max(eb.start,eb.end);
    constexpr double period = 2*std::numbers::pi;
    const I buu = dot_i(b.u,b.u), bvv = dot_i(b.v,b.v), buv = dot_i(b.u,b.v);
    const I bdet = buu*bvv-square(buv);
    const long double min_singular = std::sqrt(bdet.lo/(buu.hi+bvv.hi));
    const double trim_band = double(16*options.distance_tolerance/min_singular)+
        8192*std::numeric_limits<double>::epsilon();
    if (!(trim_band < .125)) throw Failure("Second conic angular resolution is insufficient");
    for (const auto &bracket : brackets) {
      visit();
      const double ta = double(bracket.lo/2+bracket.hi/2);
      // Rounding a narrow isolating interval can place its representative just
      // outside the bracket. Preserve strict native trim ownership and verify
      // world reconstruction; the bracket is diagnostic, not a topology ID.
      if (!(ta > std::min(ea.start,ea.end) && ta < std::max(ea.start,ea.end)))
        throw Failure("First conic trim endpoint needs identity resolution");
      const auto [x,y] = p.coordinates(I(ta));
      const auto [xb,yb] = p.coordinates({bracket.lo,bracket.hi});
      const double band = std::max(trim_band,double(8*std::max(xb.hi-xb.lo,yb.hi-yb.lo)));
      if (!(band < .125)) throw Failure("Second conic parameter enclosure is insufficient");
      const double theta = std::atan2(double(middle(y)),double(middle(x)));
      const double tb = theta+std::ceil((bl-theta)/period)*period;
      if (tb-bl > band && bh-tb < -band && tb-period < bl-band) continue;
      if (!std::isfinite(tb) || tb <= bl+band || tb >= bh-band)
        throw Failure("Second conic trim endpoint needs identity resolution");
      const Vec3 position = evaluate(a,ta), other = evaluate(b,tb);
      if (!finite(position) || !finite(other) || norm(position-other) > options.distance_tolerance)
        throw Failure("Conic root reconstruction exceeds world tolerance");
      const Vec3 ad = tangent(a,ta), bd = tangent(b,tb);
      const double transverse = norm(cross(ad/norm(ad),bd/norm(bd)));
      if (!std::isfinite(transverse) || transverse <= 4096*std::numeric_limits<double>::epsilon())
        throw Failure("Conic contact is not resolved transverse");
      for (const auto &root : result.roots)
        if (norm(root.position-position) <= 2*options.distance_tolerance)
          throw Failure("Nearby conic roots need separate identities");
      result.roots.push_back({ta,tb,position,double(bracket.lo),double(bracket.hi)});
    }
    if (ea.end < ea.start) std::reverse(result.roots.begin(),result.roots.end());
    result.state = result.roots.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
    return result;
  }
  catch (const Failure &failure) { if (error) *error = failure.what(); }
  catch (const std::exception &failure) { if (error) *error = failure.what(); }
  result.roots.clear(); result.state = EdgePlaneState::Uncertain;
  return result;
}
std::optional<ConicQuadricIntersection> intersect_conic_quadric(
    const Curve &c,const Edge &e,const Surface &support,ConicQuadricOptions options,std::string *error)
{
  if (!valid_curve(c,e) ||
      (support.kind != SurfaceKind::Sphere && support.kind != SurfaceKind::Cylinder) ||
      !finite(support.origin) || !finite(support.u) || !finite(support.v) || !finite(support.w) ||
      !(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
      !options.max_visits || options.max_visits > 1048576 || !options.max_roots || options.max_roots > 4) {
    if (error) *error = "Invalid bounded Conic/quadric request";
    return {};
  }
  ConicQuadricIntersection result;
  try {
    (void)project(c,c);
    auto p = project_quadric(c,support);
    auto visit = [&]() {
      if (result.visited == options.max_visits) throw LimitFailure("Conic/quadric visit budget exceeded");
      ++result.visited;
    };
    auto endpoint = [&](long double t) {
      if (t != 0 || (e.start != 0 && e.end != 0)) return false;
      const Vec3 point = evaluate(c,0);
      if (!finite(point)) return false;
      for (int axis = 0; axis < 3; ++axis) {
        visit(); const auto exact = detail::exact::product_sum_sign({
            {c.origin[axis]},{c.u[axis]},{-point[axis]}});
        if (!exact || *exact) return false;
      }
      for (int work = 0; work < 32; ++work) visit();
      const auto on = point_quadric_sign(point,support);
      return on && *on == 0;
    };
    std::vector<RootBracket> brackets;
    try {
      brackets = isolate_conic_roots(c,e,p,options,visit,endpoint);
    }
    catch (const RootPrecisionFailure &) {
      p.polynomial = expanded_quadric_equation(c, support, visit);
      brackets = isolate_conic_roots(c,e,p,options,visit,endpoint);
    }
    const double speed = norm(c.u)+norm(c.v);
    for (const auto &bracket : brackets) {
      visit(); const long double midpoint = bracket.lo/2+bracket.hi/2;
      const double parameter = double(midpoint);
      const bool native_endpoint = parameter == 0 && bracket.lo == 0 && bracket.hi == 0 &&
          (e.start == 0 || e.end == 0);
      if (!native_endpoint && !(parameter > std::min(e.start,e.end) && parameter < std::max(e.start,e.end)))
        throw Failure("Conic/quadric trim endpoint needs identity resolution");
      const long double uncertainty = (bracket.hi-bracket.lo+std::abs((long double)parameter-midpoint))*speed;
      const Vec3 position = evaluate(c,parameter);
      if (!finite(position) || !std::isfinite(uncertainty) || uncertainty > options.distance_tolerance ||
          !sign(p.derivative(I(parameter))))
        throw Failure("Conic/quadric root reconstruction is unresolved");
      for (double previous : result.intersection.parameters)
        if (norm(evaluate(c,previous)-position) <= 2*options.distance_tolerance)
          throw Failure("Nearby Conic/quadric roots need separate identities");
      result.intersection.parameters.push_back(parameter);
      double lower = double(bracket.lo), upper = double(bracket.hi);
      if (lower > bracket.lo) {
        lower = std::nextafter(lower, -INFINITY);
      }
      if (upper < bracket.hi) {
        upper = std::nextafter(upper, INFINITY);
      }
      result.conic_brackets.push_back({lower, upper});
    }
    if (e.end < e.start) {
      std::reverse(result.intersection.parameters.begin(), result.intersection.parameters.end());
      std::reverse(result.conic_brackets.begin(), result.conic_brackets.end());
    }
    result.intersection.state = result.intersection.parameters.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
    return result;
  }
  catch (const LimitFailure &failure) { result.limited = true; if (error) *error = failure.what(); }
  catch (const std::exception &failure) { if (error) *error = failure.what(); }
  result.intersection = {EdgePlaneState::Uncertain,{},false};
  result.conic_brackets.clear();
  return result;
}
static std::optional<ConicQuadricIntersection> intersect_quadratic_quadric_impl(
    const Curve &native,const Curve &c,const Edge &e,const Surface &support,
    ConicQuadricOptions options,double first,double last,std::string *error)
{
  if (c.kind != CurveKind::RationalQuadratic || !finite(c.origin) || !finite(c.u) || !finite(c.v) ||
      !finite(c.w) || !(c.w.x > 0 && c.w.y > 0 && c.w.z > 0) ||
      !std::isfinite(e.start) || !std::isfinite(e.end) || e.start == e.end ||
      std::min(e.start,e.end) < first || std::max(e.start,e.end) > last ||
      (support.kind != SurfaceKind::Sphere && support.kind != SurfaceKind::Cylinder) ||
      !finite(support.origin) || !finite(support.u) || !finite(support.v) || !finite(support.w) ||
      !(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
      !options.max_visits || options.max_visits > 1048576 || !options.max_roots || options.max_roots > 4) {
    if (error) *error = "Invalid rational quadratic/quadric request";
    return {};
  }
  ConicQuadricIntersection result;
  try {
    auto visit = [&]() {
      if (result.visited == options.max_visits) throw LimitFailure("Rational quadratic/quadric visit budget exceeded");
      ++result.visited;
    };
    const double largest = std::max({c.w.x,c.w.y,c.w.z}), smallest = std::min({c.w.x,c.w.y,c.w.z});
    RationalProjection p; p.dimensions = support.kind == SurfaceKind::Cylinder ? 2 : 3;
    p.unit_parameter = first == 0 && last == 1;
    p.parameter_origin = I(first);
    p.parameter_span = p.unit_parameter ? I(1) : I(last)-I(first);
    if (!(p.parameter_span.lo > 0)) throw Failure("Quadratic knot domain is unresolved");
    const std::array poles{c.origin,c.u,c.v};
    for (int j = 0; j < 3; ++j) {
      visit(); p.weights[j] = I(c.w[j])/I(largest);
      if (!(p.weights[j].lo > 0)) throw Failure("Rational quadratic weights exceed arithmetic range");
      Curve point; point.origin = poles[j]; const auto q = project_quadric(point,support);
      for (int i = 0; i < p.dimensions; ++i) p.coordinates[i][j] = q.coefficients[i][0]*p.weights[j];
    }
    I diameter;
    for (int axis = 0; axis < 3; ++axis) {
      const double low = std::min({c.origin[axis],c.u[axis],c.v[axis]});
      const double high = std::max({c.origin[axis],c.u[axis],c.v[axis]});
      diameter = diameter+(I(high)-I(low));
    }
    // Positive rational weights keep the curve in its control hull. The degree-2
    // Bernstein derivative has total absolute coefficient bound 4, giving this
    // conservative whole-domain world-speed bound, independent of root samples.
    const I bound = I(4)*(I(largest)/I(smallest))*diameter/p.parameter_span;
    const double speed = std::nextafter(double(bound.hi),INFINITY);
    if (!(speed > 0) || !std::isfinite(speed)) throw Failure("Rational quadratic speed exceeds arithmetic range");
    auto endpoint = [&](long double t) {
      if (t != e.start && t != e.end) return false;
      if (t == first || t == last) {
        const Vec3 pole = t == first ? c.origin : c.v;
        for (int work = 0; work < 32; ++work) visit();
        const auto on = point_quadric_sign(pole,support); return on && *on == 0;
      }
      // An arithmetic view of this original rational Bezier span lets the same
      // exact homogeneous predicate prove subtrim endpoints. No knots, poles or
      // weights are inserted into the native curve or rounded into a new curve.
      const RationalBSplineCurve span{2,{first,first,first,last,last,last},
          {c.origin,c.u,c.v},{c.w.x,c.w.y,c.w.z}};
      return spline_parameter_on_quadric(span,2,double(t),support,visit);
    };
    const auto brackets = isolate_conic_roots(c,e,p,options,visit,endpoint,speed);
    for (const auto &bracket : brackets) {
      visit(); const long double midpoint = bracket.lo/2+bracket.hi/2;
      const double t = double(midpoint);
      const bool native_endpoint = bracket.lo == bracket.hi && (t == e.start || t == e.end);
      if (!native_endpoint && !(t > std::min(e.start,e.end) && t < std::max(e.start,e.end)))
        throw Failure("Rational quadratic root has unresolved endpoint ownership");
      const long double uncertainty = (bracket.hi-bracket.lo+std::abs((long double)t-midpoint))*speed;
      const Vec3 position = evaluate(native,t);
      if (!finite(position) || !std::isfinite(uncertainty) || uncertainty > options.distance_tolerance ||
          !sign(p.derivative(I(t)))) throw Failure("Rational quadratic root reconstruction is unresolved");
      long double evaluation_error = 0;
      if (native_endpoint && (t == first || t == last))
        evaluation_error = norm(position-(t == first ? c.origin : c.v));
      else {
        const I parameter = p.normalized(I(t));
        const I weight = RationalProjection::value(p.weights,parameter);
        if (!(weight.lo > 0)) throw Failure("Rational quadratic evaluation denominator is unresolved");
        for (int axis = 0; axis < 3; ++axis) {
          visit(); std::array<I,4> values;
          for (int j = 0; j < 3; ++j) values[j] = I(poles[j][axis])*p.weights[j];
          const I enclosure = poles[0][axis] == poles[1][axis] && poles[0][axis] == poles[2][axis] ?
              I(poles[0][axis]) : RationalProjection::value(values,parameter)/weight;
          const long double error = std::max(std::abs((long double)position[axis]-enclosure.lo),
                                             std::abs(enclosure.hi-position[axis]));
          evaluation_error = std::hypot(evaluation_error,error);
        }
      }
      if (!std::isfinite(evaluation_error) || evaluation_error+uncertainty > options.distance_tolerance)
        throw Failure("Rational quadratic world evaluation exceeds tolerance");
      for (double other : result.intersection.parameters)
        if (norm(evaluate(native,other)-position) <= 2*options.distance_tolerance)
          throw Failure("Nearby rational quadratic roots need separate identities");
      result.intersection.parameters.push_back(t);
    }
    if (e.end < e.start) std::reverse(result.intersection.parameters.begin(),result.intersection.parameters.end());
    result.intersection.state = result.intersection.parameters.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
    return result;
  }
  catch (const LimitFailure &failure) { result.limited = true; if (error) *error = failure.what(); }
  catch (const std::exception &failure) { if (error) *error = failure.what(); }
  result.intersection = {EdgePlaneState::Uncertain,{},false}; return result;
}
std::optional<ConicQuadricIntersection> intersect_rational_quadratic_quadric(
    const Curve &c,const Edge &e,const Surface &support,ConicQuadricOptions options,std::string *error)
{
  return intersect_quadratic_quadric_impl(c,c,e,support,options,0,1,error);
}
std::optional<ConicQuadricIntersection> intersect_quadratic_bspline_quadric(
    const Curve &c,const Edge &e,const Surface &support,ConicQuadricOptions options,std::string *error)
{
  if (c.kind != CurveKind::BSpline || !c.spline) {
    if (error) *error = "Missing stored B-spline curve";
    return {};
  }
  const auto &s = *c.spline;
  if (s.degree != 2 || s.poles.size() != 3 || s.weights.size() != 3 || s.knots.size() != 6 ||
      s.knots[0] != s.knots[1] || s.knots[1] != s.knots[2] ||
      s.knots[3] != s.knots[4] || s.knots[4] != s.knots[5] || !(s.knots[0] < s.knots[5])) {
    if (error) *error = "Quadric discovery supports only a clamped one-span quadratic B-spline";
    return {};
  }
  if (!validate_spline(s,error)) return {};
  // This is an arithmetic view of the existing rational Bezier span. Native
  // evaluation, edge parameters, knots and stored curve payload remain intact.
  const Curve span{0,CurveKind::RationalQuadratic,s.poles[0],s.poles[1],s.poles[2],
      {s.weights[0],s.weights[1],s.weights[2]}};
  return intersect_quadratic_quadric_impl(c,span,e,support,options,s.knots[0],s.knots[5],error);
}
std::optional<ConicQuadricIntersection> intersect_bspline_quadric(
    const Curve &c,const Edge &e,const Surface &support,SplineQuadricOptions options,std::string *error)
{
  if (!(options.distance_tolerance > 0) || !std::isfinite(options.distance_tolerance) ||
      !options.max_visits || options.max_visits > 1048576 || !options.max_roots || options.max_roots > 131072 ||
      !options.max_spans || options.max_spans > 4096 || c.kind != CurveKind::BSpline || !c.spline ||
      c.spline->degree < 1 || c.spline->degree > 3 || c.spline->poles.size() < size_t(c.spline->degree+1) ||
      !std::isfinite(e.start) || !std::isfinite(e.end) || e.start == e.end ||
      (support.kind != SurfaceKind::Sphere && support.kind != SurfaceKind::Cylinder) ||
      !finite(support.origin) || !finite(support.u) || !finite(support.v) || !finite(support.w)) {
    if (error) *error = "Invalid or unsupported degree-1/2/3 B-spline/quadric request";
    return {};
  }
  ConicQuadricIntersection result;
  try {
    const auto &s = *c.spline; const size_t n = s.poles.size(),degree = size_t(s.degree);
    if (n > degree*options.max_spans+1) throw LimitFailure("B-spline span input exceeds its work limit");
    if (s.weights.size() != n || s.knots.size() != n+degree+1 || !validate_spline(s,error) ||
        !std::all_of(s.knots.begin(),s.knots.begin()+degree+1,[&](double t) { return t == s.knots[degree]; }) ||
        !std::all_of(s.knots.begin()+n,s.knots.end(),[&](double t) { return t == s.knots[n]; }) ||
        std::min(e.start,e.end) < s.knots[degree] || std::max(e.start,e.end) > s.knots[n]) {
      if (error) *error = "Quadric B-spline discovery requires valid clamped native trims";
      return {};
    }
    if (degree == 2 && n == 3) return intersect_quadratic_bspline_quadric(c,e,support,
        {options.distance_tolerance,options.max_visits,std::min(size_t(4),options.max_roots)},error);
    auto visit = [&]() {
      if (result.visited == options.max_visits) throw LimitFailure("B-spline/quadric aggregate work exceeded");
      ++result.visited;
    };
    auto pole_at = [&](double t) -> std::optional<size_t> {
      visit();
      if (t == s.knots[degree]) return 0;
      if (t == s.knots[n]) return n-1;
      const auto first = std::lower_bound(s.knots.begin(),s.knots.end(),t);
      const auto last = std::upper_bound(first,s.knots.end(),t);
      if (size_t(last-first) == degree) return size_t(first-s.knots.begin())-1;
      return {};
    };
    // "exact" identifies a native knot/trim parameter; its Cartesian point may
    // still require rounding and must pass the world reconstruction check.
    struct Root { Vec3 position; int derivative; bool exact,from_left = false,from_right = false; };
    std::map<double,Root> roots;
    const double low = std::min(e.start,e.end),high = std::max(e.start,e.end);
    size_t spans = 0;
    for (size_t span = degree; span < n; ++span) {
      visit(); const double a = s.knots[span],b = s.knots[span+1];
      if (a == b) continue;
      if (++spans > options.max_spans) throw LimitFailure("B-spline span budget exceeded");
      const double start = std::max(low,a),end = std::min(high,b);
      if (!(start < end)) continue;
      const auto prepared = spline_span(s,span,support,visit); const auto &p = prepared.projection;
      auto endpoint = [&](long double t) {
        if (t != a && t != b && t != low && t != high) return false;
        const auto pole = pole_at(double(t));
        if (pole) {
          for (int work = 0; work < 32; ++work) visit();
          const auto on = point_quadric_sign(s.poles[*pole],support); return on && *on == 0;
        }
        return spline_parameter_on_quadric(s,span,double(t),support,visit);
      };
      const SplineQuadricOptions policy{options.distance_tolerance,options.max_visits,2*degree,options.max_spans};
      const auto found = isolate_conic_roots(prepared.scale,{0,0,{},start,end},p,policy,visit,endpoint,prepared.speed);
      for (const auto &bracket : found) {
        visit(); const long double midpoint = bracket.lo/2+bracket.hi/2;
        const double t = double(midpoint); const bool exact = bracket.lo == bracket.hi;
        if (!exact && !(t > start && t < end)) throw Failure("B-spline span root has unresolved trim ownership");
        const Vec3 point = evaluate(c,t); const int derivative = sign(p.derivative(I(t)));
        const long double uncertainty = (bracket.hi-bracket.lo+std::abs((long double)t-midpoint))*prepared.speed;
        if (!finite(point) || !derivative || !std::isfinite(uncertainty))
          throw Failure("B-spline span root reconstruction is unresolved");
        long double evaluation_error = 0;
        const auto pole = exact ? pole_at(t) : std::nullopt;
        if (pole) evaluation_error = norm(point-s.poles[*pole]);
        else {
          const I parameter = p.normalized(I(t)); const I weight = RationalProjection::value(p.weights,parameter,p.degree);
          if (!(weight.lo > 0)) throw Failure("B-spline root weight enclosure is unresolved");
          for (int axis = 0; axis < 3; ++axis) {
            visit(); const I enclosure = RationalProjection::value(prepared.world[axis],parameter,p.degree)/weight;
            evaluation_error = std::hypot(evaluation_error,std::max(
                std::abs((long double)point[axis]-enclosure.lo),std::abs(enclosure.hi-point[axis])));
          }
        }
        if (!std::isfinite(evaluation_error) || evaluation_error+uncertainty > options.distance_tolerance)
          throw Failure("B-spline world evaluation exceeds tolerance");
        const auto previous = roots.find(t);
        if (previous != roots.end()) {
          auto &root = previous->second;
          if (!exact || !root.exact || root.position != point || root.derivative != derivative ||
              (t == a && root.from_right) || (t == b && root.from_left))
            throw Failure("B-spline knot contact lacks consistent transverse ownership");
          root.from_left |= t == b; root.from_right |= t == a; continue;
        }
        for (const auto &[parameter,root] : roots) {
          visit(); (void)parameter;
          if (norm(point-root.position) <= 2*options.distance_tolerance)
            throw Failure("Nearby spline roots need separate native identities");
        }
        if (roots.size() == options.max_roots) throw LimitFailure("B-spline aggregate root limit exceeded");
        roots.emplace(t,Root{point,derivative,exact,exact && t == b,exact && t == a});
      }
    }
    for (const auto &[t,root] : roots) {
      visit();
      if (root.exact && t > low && t < high && (!root.from_left || !root.from_right))
        throw Failure("B-spline knot root lacks both incident span proofs");
      result.intersection.parameters.push_back(t);
    }
    if (e.end < e.start) std::reverse(result.intersection.parameters.begin(),result.intersection.parameters.end());
    result.intersection.state = roots.empty() ? EdgePlaneState::Separated : EdgePlaneState::Points;
    return result;
  }
  catch (const LimitFailure &failure) { result.limited = true; if (error) *error = failure.what(); }
  catch (const std::exception &failure) { if (error) *error = failure.what(); }
  result.intersection = {EdgePlaneState::Uncertain,{},false}; return result;
}
namespace {
struct PlaneProjection {
  std::array<I, 3> coefficients;
  std::array<I, 4> cardinal_values;

  I value(I t) const
  {
    const I direct = coefficients[0] + coefficients[1] * trig(t, true) +
                     coefficients[2] * trig(t, false);
    if (sign(direct)) {
      return direct;
    }
    constexpr long double quarter = std::numbers::pi_v<long double> / 2;
    const long double nearest = std::round(middle(t) / quarter);
    const I centered = t - I(nearest) * outward(quarter, quarter);
    if (centered.lo <= -.5L || centered.hi >= .5L) {
      return direct;
    }
    const int cardinal = (int(nearest) % 4 + 4) % 4;
    const int main_axis = cardinal % 2;
    const int main_sign = cardinal < 2 ? 1 : -1;
    const int other_sign = main_axis ? -main_sign : main_sign;
    // Around this extremum, subtract the large constant in the exact
    // coefficients. Evaluate cos(centered) - 1 through its half-angle.
    return cardinal_values[cardinal] -
           I(2 * main_sign) * coefficients[1 + main_axis] *
               square(trig(I(.5L) * centered, false)) +
           I(other_sign) * coefficients[2 - main_axis] * trig(centered, false);
  }
  I derivative(I t) const
  {
    return coefficients[2] * trig(t, true) - coefficients[1] * trig(t, false);
  }
};

std::optional<PlaneProjection> conic_plane_projection(
    const std::array<std::optional<detail::exact::Expansion>, 3> &coefficients,
    const auto &visit)
{
  PlaneProjection projection;
  for (size_t i = 0; i < coefficients.size(); ++i) {
    if (!coefficients[i]) {
      return {};
    }
    for (long double term : *coefficients[i]) {
      visit();
      if (term != 0) {
        projection.coefficients[i] = projection.coefficients[i] + I(term);
      }
    }
  }
  if (!sign(projection.coefficients[0]) && !sign(projection.coefficients[1]) &&
      !sign(projection.coefficients[2]))
  {
    return {};
  }
  for (int cardinal = 0; cardinal < 4; ++cardinal) {
    auto value = *coefficients[0];
    if (!detail::exact::accumulate_scaled(
            value, *coefficients[1 + cardinal % 2], cardinal < 2 ? 1 : -1))
    {
      return {};
    }
    for (const long double term : value) {
      visit();
      if (term != 0) {
        projection.cardinal_values[cardinal] = projection.cardinal_values[cardinal] + I(term);
      }
    }
  }
  return projection;
}

std::optional<PlaneProjection> project_to_plane(const Curve &rim,
                                               const Surface &plane,
                                               const auto &visit)
{
  Surface directions = plane;
  directions.origin = {};
  using detail::exact::line_plane_value;
  return conic_plane_projection(
      {line_plane_value(plane, {0, CurveKind::Line, rim.origin}, 0),
       line_plane_value(directions, {0, CurveKind::Line, rim.u}, 0),
       line_plane_value(directions, {0, CurveKind::Line, rim.v}, 0)},
      visit);
}
std::optional<std::vector<detail::BoundedConicRoot>> isolate_projected_plane_roots(
    const Curve &conic,
    const Edge &edge,
    const PlaneProjection &projection,
    double tolerance,
    size_t &work,
    const auto &visit)
{
  const ConicQuadricOptions options{tolerance, std::min(work, size_t(131072)), 2};
  const auto crossings = isolate_conic_roots(
      conic, edge, projection, options, visit, [](long double) { return false; });
  std::vector<detail::BoundedConicRoot> result;
  for (const auto &[lo, hi] : crossings) {
    const double parameter = double(lo / 2 + hi / 2);
    double lower = double(lo), upper = double(hi);
    if (lower > lo) lower = std::nextafter(lower, -INFINITY);
    if (upper < hi) upper = std::nextafter(upper, INFINITY);
    if (lower <= std::min(edge.start, edge.end) || upper >= std::max(edge.start, edge.end) ||
        (!result.empty() && lower <= result.back().upper))
    {
      return {};
    }
    result.push_back({parameter, lower, upper});
  }
  if (edge.end < edge.start) std::reverse(result.begin(), result.end());
  return result;
}
}  // namespace

std::optional<std::vector<detail::BoundedConicRoot>> detail::bounded_conic_plane_roots(
    const Curve &conic, const Edge &edge, const Surface &plane, double tolerance, size_t &work)
try {
  if (!valid_curve(conic, edge) || plane.kind != SurfaceKind::Plane ||
      !std::isfinite(tolerance) || !(tolerance > 0))
  {
    return {};
  }
  const auto visit = [&]() {
    if (!work) {
      throw LimitFailure("Conic/plane trim exhausted its visit budget");
    }
    --work;
  };
  const auto projection = project_to_plane(conic, plane, visit);
  return projection ? isolate_projected_plane_roots(conic, edge, *projection, tolerance, work, visit) :
                      std::nullopt;
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<std::vector<detail::BoundedConicRoot>> detail::bounded_factor_conic_plane_roots(
    const CylinderFactorConic &conic,
    const Curve &stored,
    const Edge &edge,
    const Surface &plane,
    double tolerance,
    size_t &work) try
{
  if (!valid_curve(stored, edge) || plane.kind != SurfaceKind::Plane ||
      !std::isfinite(tolerance) || !(tolerance > 0))
  {
    return {};
  }
  const auto visit = [&]() {
    if (!work) {
      throw LimitFailure("Factor conic/plane trim exhausted its visit budget");
    }
    --work;
  };
  using namespace detail::exact;
  const auto multiply_add = [&](Expansion &sum, const Expansion &a, const Expansion &b) {
    for (long double factor : b) {
      visit();
      if (!accumulate_scaled(sum, a, factor)) {
        throw Failure("Factor conic/plane coefficients exceeded their exact range");
      }
    }
  };
  Surface vectors = plane;
  vectors.origin = {};
  const auto offset = line_plane_value(plane, {}, 0);
  if (!offset) {
    return {};
  }
  std::array<std::optional<Expansion>, 3> coefficients{Expansion{0}, Expansion{0}, Expansion{0}};
  multiply_add(*coefficients[0], *offset, conic.denominator);
  for (int axis = 0; axis < 3; ++axis) {
    Vec3 unit;
    unit[axis] = 1;
    const auto normal = line_plane_value(vectors, {0, CurveKind::Line, unit}, 0);
    if (!normal) {
      return {};
    }
    for (int term = 0; term < 3; ++term) {
      multiply_add(*coefficients[term], conic.coefficients[term][axis], *normal);
    }
  }
  const auto projection = conic_plane_projection(coefficients, visit);
  return projection ? isolate_projected_plane_roots(stored, edge, *projection, tolerance, work, visit) :
                      std::nullopt;
}
catch (const std::runtime_error &) {
  return {};
}

static std::optional<std::pair<Curve, I>> localize_conic_root(
    const Curve &conic, const std::array<double, 2> &bracket)
{
  if (conic.kind != CurveKind::Conic || !std::isfinite(bracket[0]) ||
      !std::isfinite(bracket[1]) || bracket[0] > bracket[1] ||
      std::max(std::abs(bracket[0]), std::abs(bracket[1])) > 1000000)
  {
    return {};
  }
  constexpr long double quarter = std::numbers::pi_v<long double> / 2;
  const int turn = int(std::round(std::midpoint(bracket[0], bracket[1]) / quarter));
  const I angle = I(.5L) * (I(bracket[0], bracket[1]) - I(turn) * outward(quarter, quarter));
  if (std::max(std::abs(angle.lo), std::abs(angle.hi)) >= .4L) {
    return {};
  }
  // Rotate the conic basis by an exact quarter turn. The half-angle
  // parameter remains small even when its original angle cannot be refined.
  const int cardinal = (turn % 4 + 4) % 4;
  const int orientation = cardinal < 2 ? 1 : -1;
  Curve relative = conic;
  relative.u = (cardinal % 2 ? conic.v : conic.u) * orientation;
  relative.v = cardinal % 2 ? conic.u * -orientation : conic.v * orientation;
  // Pad the local tangent evaluation under the interval libm convention.
  constexpr long double margin = 64 * std::numeric_limits<long double>::epsilon();
  return std::pair{std::move(relative),
                   outward(std::tan(angle.lo) - margin, std::tan(angle.hi) + margin)};
}

static std::array<detail::exact::Expansion, 5> half_angle_quadric_polynomial(
    const std::array<detail::exact::Expansion, 6> &coefficients, const auto &add)
{
  // Numerators of 1, cos, sin, cos squared, cos times sin, and sin squared
  // after multiplication by the squared half-angle denominator.
  constexpr long double basis[6][5] = {{1, 0, 2, 0, 1}, {1, 0, 0, 0, -1}, {0, 2, 0, 2, 0},
                                       {1, 0, -2, 0, 1}, {0, 2, 0, -2, 0}, {0, 0, 4, 0, 0}};
  std::array<detail::exact::Expansion, 5> polynomial;
  for (size_t harmonic = 0; harmonic < coefficients.size(); ++harmonic) {
    for (size_t power = 0; power < polynomial.size(); ++power) {
      if (basis[harmonic][power] != 0) {
        add(polynomial[power], coefficients[harmonic], basis[harmonic][power]);
      }
    }
  }
  return polynomial;
}

static detail::exact::Expansion exact_plane_ordinate(
    const Surface &plane,
    Vec3 point,
    const auto &visit,
    const std::array<detail::exact::Expansion, 3> *origin_offset = nullptr)
{
  using namespace detail::exact;
  visit();
  auto value = line_plane_value(plane, {0, CurveKind::Line, point}, 0);
  if (!value) {
    throw Failure("Could not form a conic plane equation");
  }
  if (origin_offset) {
    Surface vectors = plane;
    vectors.origin = {};
    for (int axis = 0; axis < 3; ++axis) {
      Vec3 unit;
      unit[axis] = 1;
      visit();
      const auto normal = line_plane_value(vectors, {0, CurveKind::Line, unit}, 0);
      if (!normal) {
        throw Failure("Could not form an exact conic translation");
      }
      for (const long double term : (*origin_offset)[axis]) {
        visit();
        if (!accumulate_scaled(*value, *normal, term)) {
          throw Failure("Conic translation exceeded numeric range");
        }
      }
    }
  }
  return std::move(*value);
}

std::optional<int> detail::conic_cylinder_root_height_sign(
    const Curve &conic,
    const Surface &cylinder,
    double height,
    std::array<double, 2> bracket,
    size_t &work,
    const std::array<exact::Expansion, 3> *origin_offset)
try {
  using namespace exact;
  const auto root = localize_conic_root(conic, bracket);
  if (!root || cylinder.kind != SurfaceKind::Cylinder || !std::isfinite(height)) {
    return {};
  }
  const auto &[relative, x] = *root;
  const auto visit = [&]() {
    if (!work) throw LimitFailure("Conic height proof exhausted its visit budget");
    --work;
  };
  const auto add = [&](Expansion &value, const Expansion &term, long double scale) {
    visit();
    if (!accumulate_scaled(value, term, scale)) {
      throw Failure("Exact conic height arithmetic exceeded numeric range");
    }
  };
  const auto [coefficients, determinant] = exact_quadric_equation(
      relative, cylinder, visit, origin_offset);
  const auto quadric = half_angle_quadric_polynomial(coefficients, add);
  const Surface radial{0, SurfaceKind::Plane, {}, cylinder.u, cylinder.v};
  const auto ordinate = [&](Vec3 point) { return exact_plane_ordinate(radial, point, visit); };
  Expansion constant = exact_plane_ordinate(radial, relative.origin, visit, origin_offset);
  add(constant, ordinate(cylinder.origin), -1);
  add(constant, ordinate(cylinder.w), -height);
  const Expansion cosine = ordinate(relative.u);
  std::array<Expansion, 3> fence{constant, {}, constant};
  add(fence[0], cosine, 1);
  add(fence[1], ordinate(relative.v), 2);
  add(fence[2], cosine, -1);
  const auto expansion_sign = [](const Expansion &value) {
    return value.empty() ? 0 : (value.back() > 0) - (value.back() < 0);
  };
  const auto evaluate_sign = [&](const auto &polynomial, long double t) {
    Expansion value = polynomial.back();
    for (size_t i = polynomial.size() - 1; i > 0; --i) {
      Expansion next = polynomial[i - 1];
      add(next, value, t);
      value = std::move(next);
    }
    return expansion_sign(value);
  };
  long double lo = x.lo, hi = x.hi;
  const int left = evaluate_sign(quadric, lo), right = evaluate_sign(quadric, hi);
  const int handedness = expansion_sign(determinant);
  if (!handedness || !left || !right || left == right) {
    return {};
  }
  I derivative;
  for (size_t i = quadric.size() - 1; i > 0; --i) {
    I coefficient;
    for (const long double term : quadric[i]) {
      visit();
      coefficient = coefficient + I(term);
    }
    derivative = derivative * I(lo, hi) + I(i) * coefficient;
  }
  if (sign(derivative) != right) {
    return {};
  }
  if (std::all_of(fence.begin(), fence.end(), [&](const Expansion &coefficient) {
        return expansion_sign(coefficient) == 0;
      }))
  {
    // The whole conic lies in the exact height plane. Its isolated root
    // may be irrational, so bisection alone cannot prove this equality.
    return 0;
  }
  while (true) {
    const int start_sign = evaluate_sign(fence, lo);
    if (start_sign && evaluate_sign(fence, hi) == start_sign) {
      // Twice the interior quadratic Bernstein coefficient. All three
      // signs must agree to certify the height over the whole root bracket.
      Expansion control, quadratic;
      add(control, fence[0], 2);
      add(control, fence[1], lo);
      add(control, fence[1], hi);
      add(quadratic, fence[2], 2 * lo);
      add(control, quadratic, hi);
      if (expansion_sign(control) == start_sign) {
        return start_sign * handedness;
      }
    }
    const long double middle = std::midpoint(lo, hi);
    if (!(lo < middle && middle < hi)) {
      return {};
    }
    const int side = evaluate_sign(quadric, middle);
    if (!side) {
      return evaluate_sign(fence, middle) * handedness;
    }
    (side == left ? lo : hi) = middle;
  }
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<int> detail::conic_plane_root_quadric_sign(
    const Curve &conic,
    const Surface &plane,
    const Surface &quadric,
    std::array<double, 2> bracket,
    size_t &work,
    const std::array<exact::Expansion, 3> *origin_offset)
try {
  using namespace exact;
  const auto root = localize_conic_root(conic, bracket);
  if (!root || plane.kind != SurfaceKind::Plane ||
      (quadric.kind != SurfaceKind::Cylinder && quadric.kind != SurfaceKind::Sphere))
  {
    return {};
  }
  const auto &[relative, x] = *root;
  const auto visit = [&]() {
    if (!work) throw LimitFailure("Conic root classification exhausted its visit budget");
    --work;
  };
  const auto add = [&](Expansion &value, const Expansion &term, long double scale) {
    visit();
    if (!accumulate_scaled(value, term, scale)) {
      throw Failure("Conic root classification exceeded numeric range");
    }
  };
  Surface vectors = plane;
  vectors.origin = {};
  const Expansion constant = exact_plane_ordinate(plane, relative.origin, visit, origin_offset);
  const Expansion cosine = exact_plane_ordinate(vectors, relative.u, visit);
  std::array<Expansion, 3> equation{constant, {}, constant};
  add(equation[0], cosine, 1);
  add(equation[1], exact_plane_ordinate(vectors, relative.v, visit), 2);
  add(equation[2], cosine, -1);

  const auto enclose = [&](const Expansion &value) {
    I result;
    for (const long double term : value) {
      visit();
      result = result + I(term);
    }
    return result;
  };
  const auto evaluate_exact = [&](const auto &polynomial, long double t) {
    Expansion value = polynomial.back();
    for (size_t i = polynomial.size() - 1; i > 0; --i) {
      Expansion next = polynomial[i - 1];
      add(next, value, t);
      value = std::move(next);
    }
    return value;
  };
  const auto expansion_sign = [](const Expansion &value) {
    return value.empty() ? 0 : (value.back() > 0) - (value.back() < 0);
  };
  const int left = expansion_sign(evaluate_exact(equation, x.lo));
  const int right = expansion_sign(evaluate_exact(equation, x.hi));
  if (!left || !right || left == right ||
      sign(I(2) * enclose(equation[2]) * x + enclose(equation[1])) != right)
  {
    return {};
  }
  const auto [harmonics, determinant] = exact_quadric_equation(
      relative, quadric, visit, origin_offset);
  if (!expansion_sign(determinant)) {
    return {};
  }
  const auto side = half_angle_quadric_polynomial(harmonics, add);
  std::array<I, 4> derivatives;
  for (size_t i = 1; i < side.size(); ++i) {
    derivatives[i - 1] = I(i) * enclose(side[i]);
  }
  long double lo = x.lo, hi = x.hi;
  while (true) {
    // Evaluate the potentially cancelled constant at the center exactly.
    // The interval derivative then bounds the side at every possible root.
    const long double center = std::midpoint(lo, hi);
    const auto value = evaluate_exact(side, center);
    const I range(lo, hi);
    I derivative = derivatives.back();
    for (size_t i = derivatives.size() - 1; i > 0; --i) {
      derivative = derivative * range + derivatives[i - 1];
    }
    if (const int side_sign = sign(enclose(value) + derivative * (range - I(center)))) {
      return side_sign;
    }
    if (!(lo < center && center < hi)) {
      return {};
    }
    const int at_center = expansion_sign(evaluate_exact(equation, center));
    if (!at_center) {
      return expansion_sign(value);
    }
    (at_center == left ? lo : hi) = center;
  }
}
catch (const std::runtime_error &) {
  return {};
}

std::optional<std::vector<detail::BoundedConicRoot>> detail::bounded_conic_cylinder_tangencies(
    const Curve &conic, const Edge &edge, const Surface &cylinder, double tolerance, size_t &work)
{
  using exact::line_plane_sign;
  if (!valid_curve(conic, edge) || cylinder.kind != SurfaceKind::Cylinder || work < 16) {
    return {};
  }
  work -= 16;
  const Surface plane{0, SurfaceKind::Plane, conic.origin, conic.u, conic.v};
  const auto support = intersect_plane_cylinder_generators(plane, cylinder);
  if (!support || !support->tangent || support->curves.size() != 1) {
    return {};
  }
  const Curve &generator = support->curves.front();
  const Surface meridian{0, SurfaceKind::Plane, cylinder.origin, cylinder.w,
                         generator.origin - cylinder.origin};
  const auto center_side = line_plane_sign(plane, {0, CurveKind::Line, cylinder.origin}, 0);
  if (generator.u != cylinder.w || !center_side || !*center_side ||
      line_plane_sign(plane, generator, 0) != 0 || line_plane_sign(plane, generator, 1) != 0 ||
      line_plane_sign(meridian, generator, 0) != 0 || line_plane_sign(meridian, generator, 1) != 0)
  {
    return {};
  }
  const auto exact_roots = exact_conic_plane_contacts(conic, edge, meridian, work);
  if (!exact_roots) {
    return bounded_conic_plane_roots(conic, edge, meridian, tolerance, work);
  }
  Surface directions = meridian;
  directions.origin = {};
  std::vector<BoundedConicRoot> result;
  for (const double parameter : *exact_roots) {
    if (!work) return {};
    --work;
    const auto jet = native_endpoint_jet(conic, parameter, 1);
    const auto crossing = jet ? line_plane_sign(directions, {0, CurveKind::Line, jet->direction}, 0) :
                               std::nullopt;
    if (!crossing || !*crossing) {
      return {};
    }
    result.push_back({parameter, parameter, parameter});
  }
  return result;
}

std::optional<std::vector<detail::BoundedConicRoot>> detail::bounded_factored_rim_roots(
    const Curve &rim,
    const Edge &edge,
    const ExactPlaneEquation &plane,
    const Surface &opposing,
    const double tolerance,
    size_t &work,
    const std::array<exact::Expansion, 3> *rim_translation)
try {
  if (!valid_curve(rim, edge) || opposing.kind != SurfaceKind::Cylinder ||
      !std::isfinite(tolerance) || !(tolerance > 0))
  {
    return {};
  }
  const auto visit = [&]() {
    if (!work) {
      throw LimitFailure("Factored rim trim exhausted its visit budget");
    }
    --work;
  };
  auto constant = factor_plane_value(plane, rim.origin, true);
  if (constant && rim_translation) {
    for (int axis = 0; axis < 3; ++axis) {
      for (const long double term : (*rim_translation)[axis]) {
        visit();
        if (!exact::accumulate_scaled(*constant, plane[axis], term)) {
          return {};
        }
      }
    }
  }
  const auto projection = conic_plane_projection(
      {std::move(constant),
       factor_plane_value(plane, rim.u, false),
       factor_plane_value(plane, rim.v, false)},
      visit);
  if (!projection) return {};
  const ConicQuadricOptions options{tolerance, std::min(work, size_t(131072)), 2};
  const auto crossings = isolate_conic_roots(
      rim, edge, *projection, options, visit, [](long double) { return false; });
  std::vector<BoundedConicRoot> result;
  if (crossings.empty()) {
    return result;
  }
  const auto original = intersect_conic_quadric(
      rim, edge, opposing, {tolerance, std::min(work, size_t(131072)), 4});
  if (!original || original->visited > work) {
    return {};
  }
  work -= original->visited;
  if (original->intersection.state != EdgePlaneState::Points ||
      original->intersection.parameters.size() != original->conic_brackets.size())
  {
    return {};
  }
  std::optional<QuadricProjection> translated_quadric;
  const auto [start, end] = std::minmax(edge.start, edge.end);
  const long double speed = (long double)norm(rim.u) + norm(rim.v);
  for (const RootBracket &crossing : crossings) {
    std::optional<BoundedConicRoot> canonical;
    for (size_t i = 0; i < original->conic_brackets.size(); ++i) {
      visit();
      const auto [lower, upper] = original->conic_brackets[i];
      const bool overlaps = crossing.lo <= upper && lower <= crossing.hi;
      const I combined{std::min(crossing.lo, (long double)lower),
                       std::max(crossing.hi, (long double)upper)};
      const long double movement = (combined.hi - combined.lo) * speed;
      const bool rounded_lift = rim_translation &&
                                std::nextafter(movement, inf) <= tolerance / 16;
      bool matches = false;
      if (overlaps) {
        const int left = sign(projection->value(I(lower)));
        const int right = sign(projection->value(I(upper)));
        matches = (left && right && left != right) || rounded_lift;
      }
      else if (rounded_lift) {
        // Both endpoints of the displacement have complete root inventories.
        // Match disjoint brackets only if one transverse root persists in this
        // interval for every position between the stored rim and its lift.
        const long double padding = tolerance / (64 * speed);
        const I tube = outward(combined.lo - padding, combined.hi + padding);
        if (start < tube.lo && tube.hi < end &&
            std::ranges::none_of(original->conic_brackets, [&](const auto &candidate) {
              visit();
              return &candidate != &original->conic_brackets[i] &&
                     candidate.lower <= tube.hi && tube.lo <= candidate.upper;
            }))
        {
          if (!translated_quadric) {
            translated_quadric = project_quadric(rim, opposing, rim_translation);
          }
          const int slope = sign(translated_quadric->derivative(tube));
          matches = slope && sign(translated_quadric->value(I(tube.lo))) == -slope &&
                    sign(translated_quadric->value(I(tube.hi))) == slope;
        }
      }
      if (!matches || !sign(projection->derivative(combined))) {
        continue;
      }
      if (canonical) {
        return {};
      }
      canonical = {original->intersection.parameters[i],
                   overlaps ? lower : std::nextafter(double(combined.lo), -INFINITY),
                   overlaps ? upper : std::nextafter(double(combined.hi), INFINITY)};
    }
    if (!canonical || std::ranges::any_of(result, [&](const auto &root) {
          return root.parameter == canonical->parameter;
        }))
    {
      return {};
    }
    result.push_back(*canonical);
  }
  if (edge.end < edge.start) {
    std::reverse(result.begin(), result.end());
  }
  return result;
}
catch (const std::runtime_error &) {
  return {};
}

}  // namespace blender::solid
