// make_prism_test.cpp — acceptance tests for T-075: cad::ops::make_prism in cad/ops/prism.hpp, the
// prism with its geometry: planes on the faces, lines on the edges, tolerances, and input checks.
//
// - the box over a 2 x 1 rectangle, height 3: every plane (origin, normal, x and y directions) and
//   every edge range exactly, every tolerance;
// - random convex bases (3 to 20 points) and star-shaped bases in random positions and orientations
//   with slanted heights: check_topology and check_geometry empty, each surface and curve given by
//   the task's fixed formula bit for bit, every face normal pointing out of the solid;
// - each input error, its boundary (inclusive or strict as the task says), and the order the
//   errors are tested in; on an error the body is empty.
#include "cad/ops/prism.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

namespace t = cad::topo;
namespace o = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using Pts = std::vector<Point3>;

namespace {

const double kTol = 1e-7;
const double kNan = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

// The same bits: exact equality without -Wfloat-equal.
bool eq(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool eq(Vec3 a, Vec3 b) { return eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z); }
bool eq(Point3 a, Point3 b) { return eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z); }
bool eq(const cad::geom::Plane& a, const cad::geom::Plane& b) {
  return eq(a.origin, b.origin) && eq(a.normal, b.normal) && eq(a.x_dir, b.x_dir) && eq(a.y_dir, b.y_dir);
}
bool eq(const cad::geom::Line& a, const cad::geom::Line& b) { return eq(a.origin, b.origin) && eq(a.dir, b.dir); }

// Equal as numbers (so -0 equals 0; NaN equals nothing): for hand-written expected values.
bool num(double a, double b) { return a <= b && b <= a; }
bool num(Vec3 a, Vec3 b) { return num(a.x, b.x) && num(a.y, b.y) && num(a.z, b.z); }
bool num(Point3 a, Point3 b) { return num(a.x, b.x) && num(a.y, b.y) && num(a.z, b.z); }

bool empty_body(const t::Body& b) {
  return b.vertices.empty() && b.edges.empty() && b.coedges.empty() && b.loops.empty() && b.faces.empty() &&
         b.shells.empty() && b.lumps.empty() && b.planes.empty() && b.lines.empty();
}

o::PrismError err(const Pts& base, Vec3 h, double tol) { return o::make_prism(base, h, tol).error; }

// Uniform in [lo, hi) from a fixed generator (the same on every platform).
struct Rng {
  std::mt19937 g;
  explicit Rng(unsigned seed) : g(seed) {}
  double operator()(double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); }
};

// A random unit vector, and a random unit vector perpendicular to unit v.
Vec3 unit(Rng& rng) {
  for (;;)
    if (const auto u = cad::math::normalized(Vec3{rng(-1, 1), rng(-1, 1), rng(-1, 1)}, 0.1)) return *u;
}
Vec3 unit_perp(Rng& rng, Vec3 v) {
  for (;;)
    if (const auto u = cad::math::normalized(cad::math::cross(v, unit(rng)), 0.1)) return *u;
}

// The task's formulas, computed here the same way, so a different formula shows as different bits.
Vec3 fan_normal(const Pts& p) {
  Vec3 n{0.0, 0.0, 0.0};
  for (std::size_t k = 1; k + 1 < p.size(); ++k) n = n + cad::math::cross(p[k] - p[0], p[k + 1] - p[0]);
  return *cad::math::normalized(n, 0.0);
}

// Checks one valid prism thoroughly. convex: also every vertex is on or inside every face's plane.
void check_prism(const Pts& base, Vec3 h, double tol, bool convex) {
  const o::PrismBuild r = o::make_prism(base, h, tol);
  CAD_CHECK(r.error == o::PrismError::none);
  if (r.error != o::PrismError::none) return;
  const t::Body& b = r.body;
  const std::size_t n = base.size();
  CAD_CHECK(b.vertices.size() == 2 * n && b.edges.size() == 3 * n && b.faces.size() == n + 2);
  CAD_CHECK(t::check_topology(b).empty());
  CAD_CHECK(t::check_geometry(b).empty());
  CAD_CHECK(eq(b.tol, tol));
  // Surfaces: one plane per face, in face order, by the fixed formulas.
  const Vec3 nh = fan_normal(base);
  const Vec3 x0 = base[1] - base[0];
  CAD_CHECK(b.planes.size() == n + 2);
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    const t::Face& face = b.faces[f];
    CAD_CHECK(face.surface.kind == t::SurfaceKind::plane && face.surface.index == f && !face.reversed);
    cad::geom::Plane want;
    if (f == 0) {
      want = *cad::geom::make_plane(base[0] + h, nh, x0, 0.0);
    } else if (f == 1) {
      want = *cad::geom::make_plane(base[0], -nh, x0, 0.0);
    } else {
      const std::size_t k = f - 2;
      const Vec3 d = base[(k + 1) % n] - base[k];
      want = *cad::geom::make_plane(base[k], cad::math::cross(d, h), d, 0.0);
      // Outward: the base runs anticlockwise about nh, so outward is along cross(d, nh).
      CAD_CHECK(cad::math::dot(b.planes[f].normal, cad::math::cross(d, nh)) > 0.0);
    }
    CAD_CHECK(eq(b.planes[f], want));
    if (convex)
      for (const t::Vertex& v : b.vertices) CAD_CHECK(cad::geom::signed_distance(b.planes[f], v.point) <= tol);
  }
  CAD_CHECK(cad::math::dot(b.planes[0].normal, h) > 0.0);
  CAD_CHECK(cad::math::dot(b.planes[1].normal, h) < 0.0);
  // Curves: one line per edge, in edge order, from v0 to v1, t0 = 0 and t1 the length.
  CAD_CHECK(b.lines.size() == 3 * n);
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    const t::Edge& e = b.edges[i];
    const Point3 a = t::at(b, e.v0).point, z = t::at(b, e.v1).point;
    CAD_CHECK(e.curve.kind == t::CurveKind::line && e.curve.index == i);
    CAD_CHECK(eq(b.lines[i], *cad::geom::line_through(a, z, 0.0)));
    CAD_CHECK(eq(e.t0, 0.0) && eq(e.t1, cad::math::length(z - a)));
    CAD_CHECK(eq(e.tol, tol));
  }
  for (const t::Vertex& v : b.vertices) CAD_CHECK(eq(v.tol, tol));
  for (std::size_t k = 0; k < n; ++k) {
    CAD_CHECK(eq(b.vertices[k].point, base[k]));
    CAD_CHECK(eq(b.vertices[n + k].point, base[k] + h));
  }
}

// A base of n points around centre c in the plane spanned by unit x and y, anticlockwise about
// cross(x, y): radius from r(k), angle 2 pi k / n plus a jitter below a quarter step.
template <class R>
Pts ring(std::size_t n, Point3 c, Vec3 x, Vec3 y, Rng& rng, R radius) {
  Pts p;
  for (std::size_t k = 0; k < n; ++k) {
    const double step = 2.0 * std::numbers::pi / static_cast<double>(n);
    const double a = step * static_cast<double>(k) + rng(-0.25, 0.25) * step;
    const double r = radius(k);
    p.push_back(c + x * (r * std::cos(a)) + y * (r * std::sin(a)));
  }
  return p;
}

}  // namespace

CAD_TEST(box) {
  const Pts base{{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}};
  const o::PrismBuild r = o::make_prism(base, Vec3{0, 0, 3}, kTol);
  CAD_CHECK(r.error == o::PrismError::none);
  const t::Body& b = r.body;
  CAD_CHECK(b.planes.size() == 6 && b.lines.size() == 12);
  if (b.planes.size() != 6 || b.lines.size() != 12) return;
  // Face 0 top, 1 bottom, 2 + k the side over base edge k -> k + 1.
  const Point3 origin[6] = {{0, 0, 3}, {0, 0, 0}, {0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}};
  const Vec3 normal[6] = {{0, 0, 1}, {0, 0, -1}, {0, -1, 0}, {1, 0, 0}, {0, 1, 0}, {-1, 0, 0}};
  const Vec3 xdir[6] = {{1, 0, 0}, {1, 0, 0}, {1, 0, 0}, {0, 1, 0}, {-1, 0, 0}, {0, -1, 0}};
  for (std::size_t f = 0; f < 6; ++f) {
    CAD_CHECK(num(b.planes[f].origin, origin[f]));
    CAD_CHECK(num(b.planes[f].normal, normal[f]));
    CAD_CHECK(num(b.planes[f].x_dir, xdir[f]));
    CAD_CHECK(num(b.planes[f].y_dir, cad::math::cross(normal[f], xdir[f])));
  }
  // Edges E0 .. E11 = (0,1)(1,2)(2,3)(3,0)(0,4)(1,5)(2,6)(3,7)(4,5)(5,6)(6,7)(7,4).
  const double len[12] = {2, 1, 2, 1, 3, 3, 3, 3, 2, 1, 2, 1};
  const Vec3 dir[12] = {{1, 0, 0},  {0, 1, 0}, {-1, 0, 0}, {0, -1, 0}, {0, 0, 1},  {0, 0, 1},
                        {0, 0, 1},  {0, 0, 1}, {1, 0, 0},  {0, 1, 0},  {-1, 0, 0}, {0, -1, 0}};
  for (std::size_t i = 0; i < 12; ++i) {
    CAD_CHECK(num(b.edges[i].t0, 0.0) && num(b.edges[i].t1, len[i]));
    CAD_CHECK(num(b.lines[i].dir, dir[i]));
    CAD_CHECK(num(b.lines[i].origin, t::at(b, b.edges[i].v0).point));
  }
  check_prism(base, Vec3{0, 0, 3}, kTol, true);
  // The same box built downward from a clockwise-from-above base is valid too.
  check_prism(Pts{{0, 0, 0}, {0, 1, 0}, {2, 1, 0}, {2, 0, 0}}, Vec3{0, 0, -3}, kTol, true);
}

CAD_TEST(random_convex_prisms) {
  Rng rng(7401);
  for (int trial = 0; trial < 200; ++trial) {
    const std::size_t n = 3 + static_cast<std::size_t>(trial % 18);
    const Vec3 nz = unit(rng);
    const Vec3 x = unit_perp(rng, nz);
    const Vec3 y = cad::math::cross(nz, x);
    const Point3 c{rng(-100, 100), rng(-100, 100), rng(-100, 100)};
    const double r0 = rng(1, 3);
    const Pts base = ring(n, c, x, y, rng, [r0](std::size_t) { return r0; });
    const Vec3 h = nz * rng(0.5, 5) + x * rng(-2, 2) + y * rng(-2, 2);
    check_prism(base, h, kTol, true);
  }
}

CAD_TEST(star_prisms) {
  Rng rng(7402);
  for (int trial = 0; trial < 60; ++trial) {
    const std::size_t n = 2 * (3 + static_cast<std::size_t>(trial % 6));
    const Vec3 nz = unit(rng);
    const Vec3 x = unit_perp(rng, nz);
    const Vec3 y = cad::math::cross(nz, x);
    const Point3 c{rng(-10, 10), rng(-10, 10), rng(-10, 10)};
    const Pts base = ring(n, c, x, y, rng, [](std::size_t k) { return k % 2 == 0 ? 3.0 : 1.0; });
    const Vec3 h = nz * rng(0.5, 5) + x * rng(-1, 1);
    check_prism(base, h, kTol, false);
  }
}

CAD_TEST(too_few_points_and_bad_tolerance) {
  CAD_CHECK(err({}, Vec3{0, 0, 1}, kTol) == o::PrismError::too_few_points);
  CAD_CHECK(err({{0, 0, 0}}, Vec3{0, 0, 1}, kTol) == o::PrismError::too_few_points);
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}}, Vec3{0, 0, 1}, kTol) == o::PrismError::too_few_points);
  const Pts tri{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  for (double tol : {0.0, -1.0, -0.0, kNan, kInf, -kInf})
    CAD_CHECK(err(tri, Vec3{0, 0, 1}, tol) == o::PrismError::bad_tolerance);
  CAD_CHECK(err(tri, Vec3{0, 0, 1}, std::numeric_limits<double>::denorm_min()) == o::PrismError::none);
  const o::PrismBuild r = o::make_prism({{0, 0, 0}, {1, 0, 0}}, Vec3{0, 0, 1}, kTol);
  CAD_CHECK(empty_body(r.body));
}

CAD_TEST(not_finite) {
  const Pts tri{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  for (std::size_t k = 0; k < 3; ++k)
    for (int axis = 0; axis < 3; ++axis)
      for (double bad : {kNan, kInf, -kInf}) {
        Pts p = tri;
        (axis == 0 ? p[k].x : axis == 1 ? p[k].y : p[k].z) = bad;
        CAD_CHECK(err(p, Vec3{0, 0, 1}, kTol) == o::PrismError::not_finite);
      }
  for (int axis = 0; axis < 3; ++axis)
    for (double bad : {kNan, kInf}) {
      Vec3 h{0, 0, 1};
      (axis == 0 ? h.x : axis == 1 ? h.y : h.z) = bad;
      CAD_CHECK(err(tri, h, kTol) == o::PrismError::not_finite);
    }
  CAD_CHECK(empty_body(o::make_prism({{0, 0, 0}, {1, kNan, 0}, {0, 1, 0}}, Vec3{0, 0, 1}, kTol).body));
}

CAD_TEST(degenerate_base) {
  const Vec3 up{0, 0, 1};
  // A point repeated, inside the list or across the closing edge.
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}, {1, 0, 0}, {1, 1, 0}}, up, kTol) == o::PrismError::degenerate_base);
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 0, 0}}, up, kTol) == o::PrismError::degenerate_base);
  // An edge of exactly tol is too short (strict); a little longer is fine.
  const double tol = 0.5;
  CAD_CHECK(err({{0, 0, 0}, {0.5, 0, 0}, {0.5, 2, 0}, {0, 2, 0}}, up, tol) == o::PrismError::degenerate_base);
  CAD_CHECK(err({{0, 0, 0}, {0.625, 0, 0}, {0.625, 2, 0}, {0, 2, 0}}, up, tol) == o::PrismError::none);
  // Collinear points: no area.
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, up, kTol) == o::PrismError::degenerate_base);
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {1, 0, 0}}, up, kTol) == o::PrismError::degenerate_base);
  // A sliver: the fan normal's length (twice the area) must exceed tol * tol. With tol = 2^-10 and a
  // triangle of height e over a unit base, that length is e exactly.
  const double tp = std::ldexp(1.0, -10);
  auto sliver = [&](double e) { return err({{0, 0, 0}, {1, 0, 0}, {0.5, e, 0}}, up, tp); };
  CAD_CHECK(sliver(std::ldexp(1.0, -21)) == o::PrismError::degenerate_base);
  CAD_CHECK(sliver(std::ldexp(1.0, -20)) == o::PrismError::degenerate_base);
  CAD_CHECK(sliver(std::ldexp(1.0, -19)) == o::PrismError::none);
  CAD_CHECK(empty_body(o::make_prism({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, up, kTol).body));
}

CAD_TEST(not_planar) {
  // The unit square with corner 2 lifted by d: the fan normal is (-d, -d, 2) and corners 1 and 3
  // are d / |(-d, -d, 2)|, about d / 2, from the plane through corner 0.
  const double tol = std::ldexp(1.0, -10);
  auto lifted = [&](double d) { return err({{0, 0, 0}, {1, 0, 0}, {1, 1, d}, {0, 1, 0}}, Vec3{0, 0, 1}, tol); };
  CAD_CHECK(lifted(tol) == o::PrismError::none);
  CAD_CHECK(lifted(1.9 * tol) == o::PrismError::none);
  CAD_CHECK(lifted(2.1 * tol) == o::PrismError::not_planar);
  CAD_CHECK(lifted(4.0 * tol) == o::PrismError::not_planar);
  CAD_CHECK(lifted(-4.0 * tol) == o::PrismError::not_planar);
  // A point off the plane far down the list (not only the first few are tested).
  Pts p;
  for (int k = 0; k < 12; ++k) {
    const double a = 2.0 * std::numbers::pi * k / 12.0;
    p.push_back(Point3{std::cos(a), std::sin(a), 0.0});
  }
  CAD_CHECK(err(p, Vec3{0, 0, 1}, kTol) == o::PrismError::none);
  p[11].z = 1e-3;
  CAD_CHECK(err(p, Vec3{0, 0, 1}, kTol) == o::PrismError::not_planar);
  CAD_CHECK(empty_body(o::make_prism(p, Vec3{0, 0, 1}, kTol).body));
  // Every point is tested, the last one too: in this pentagon, lifting the last point by d moves it
  // about 0.4 d from the fan plane through point 0, and the others at most 0.2 d.
  auto house = [](double d) {
    return err({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {-3, 0.5, d}}, Vec3{0, 0, 1}, 0.003);
  };
  CAD_CHECK(house(0.005) == o::PrismError::none);
  CAD_CHECK(house(0.01) == o::PrismError::not_planar);
}

CAD_TEST(flat_and_clockwise) {
  const Pts sq{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
  const double tol = std::ldexp(1.0, -10);
  // The height's component along the base normal must exceed tol (strict).
  CAD_CHECK(err(sq, Vec3{1, 0, 0}, tol) == o::PrismError::flat);
  CAD_CHECK(err(sq, Vec3{0, 0, 0}, tol) == o::PrismError::flat);
  CAD_CHECK(err(sq, Vec3{5, 3, tol}, tol) == o::PrismError::flat);
  CAD_CHECK(err(sq, Vec3{5, 3, -tol}, tol) == o::PrismError::flat);
  CAD_CHECK(err(sq, Vec3{5, 3, 2 * tol}, tol) == o::PrismError::none);
  // A height against the base's turning direction: clockwise seen from where height points.
  CAD_CHECK(err(sq, Vec3{0, 0, -1}, tol) == o::PrismError::clockwise);
  CAD_CHECK(err(sq, Vec3{5, 3, -2 * tol}, tol) == o::PrismError::clockwise);
  const Pts cw{{0, 0, 0}, {0, 1, 0}, {1, 1, 0}, {1, 0, 0}};
  CAD_CHECK(err(cw, Vec3{0, 0, 1}, tol) == o::PrismError::clockwise);
  CAD_CHECK(err(cw, Vec3{0, 0, -1}, tol) == o::PrismError::none);
  CAD_CHECK(empty_body(o::make_prism(cw, Vec3{0, 0, 1}, tol).body));
  CAD_CHECK(empty_body(o::make_prism(sq, Vec3{1, 0, 0}, tol).body));
}

CAD_TEST(error_order) {
  // When several rules fail, the first in the order too_few_points, bad_tolerance, not_finite,
  // degenerate_base, not_planar, flat, clockwise is reported.
  CAD_CHECK(err({{kNan, 0, 0}, {kNan, 0, 0}}, Vec3{0, 0, 0}, 0.0) == o::PrismError::too_few_points);
  CAD_CHECK(err({{kNan, 0, 0}, {kNan, 0, 0}, {0, 0, 0}}, Vec3{0, 0, 1}, 0.0) == o::PrismError::bad_tolerance);
  CAD_CHECK(err({{1, 0, 0}, {1, 0, 0}, {0, 0, kInf}}, Vec3{0, 0, 1}, kTol) == o::PrismError::not_finite);
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}, {1, 0, 0}, {1, 1, 5}}, Vec3{0, 0, 1}, kTol) == o::PrismError::degenerate_base);
  CAD_CHECK(err({{0, 0, 0}, {1, 0, 0}, {1, 1, 0.5}, {0, 1, 0}}, Vec3{1, 0, 0}, kTol) == o::PrismError::not_planar);
  CAD_CHECK(err({{0, 0, 0}, {0, 1, 0}, {1, 1, 0}, {1, 0, 0}}, Vec3{1, 0, 0}, kTol) == o::PrismError::flat);
}
