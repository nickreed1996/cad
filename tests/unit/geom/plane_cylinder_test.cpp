// plane_cylinder_test.cpp — acceptance tests for T-049: intersect(Plane, Cylinder) in
// cad/geom/plane_cylinder.hpp.
//
// No trigonometry is involved, so exact cases are checked exactly.
// - perpendicular planes: a circle in the cylinder's frame, either plane normal direction;
// - planes parallel to the axis: two lines, one (touching), none;
// - an oblique plane: the ellipse's centre, axes, frame and semi-axes;
// - the two strict tolerances and NaN;
// - random cylinders with random oblique, parallel and perpendicular planes: every point of the
//   section lies on both the plane and the cylinder.
#include "cad/geom/plane_cylinder.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

using cad::geom::Circle;
using cad::geom::Cylinder;
using cad::geom::Ellipse;
using cad::geom::Line;
using cad::geom::Plane;
using cad::geom::PlaneCylinderSection;
using cad::math::Point3;
using cad::math::Vec3;
namespace g = cad::geom;
namespace m = cad::math;
using Kind = PlaneCylinderSection::Kind;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

// The plane through o with normal nrm (axes chosen by make_plane).
Plane plane(Point3 o, Vec3 nrm) { return *g::make_plane(o, nrm, Vec3{0.3, 0.7, 0.1}, 1e-9); }

// The plane x = c: normal +X.
Plane plane_x(double c) { return Plane{Point3{c, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}; }

}  // namespace

static_assert(noexcept(g::intersect(Plane{}, Cylinder{}, 0.0, 0.0)));

CAD_TEST(defaults) {
  const PlaneCylinderSection s;
  CAD_CHECK(s.kind == Kind::none);
  CAD_CHECK(s.line_count == 0);
}

CAD_TEST(perpendicular_planes_give_circles) {
  // Unit cylinder around Z; the plane z = 3.
  const Plane up{Point3{4, -2, 3}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
  const PlaneCylinderSection s = g::intersect(up, Cylinder{}, 0.0, 0.0);
  CAD_CHECK(s.kind == Kind::circle);
  CAD_CHECK_EXACT(s.circle.radius, 1.0);
  CAD_CHECK_EXACT(s.circle.frame.origin.x, 0.0);
  CAD_CHECK_EXACT(s.circle.frame.origin.y, 0.0);
  CAD_CHECK_EXACT(s.circle.frame.origin.z, 3.0);
  // The cylinder's frame, moved: the circle's t is the cylinder's u.
  CAD_CHECK_EXACT(s.circle.frame.x_dir.x, 1.0);
  CAD_CHECK_EXACT(s.circle.frame.y_dir.y, 1.0);
  CAD_CHECK_EXACT(s.circle.frame.normal.z, 1.0);
  // The same plane with its normal pointing down: same circle.
  const Plane down{Point3{0, 0, 3}, Vec3{1, 0, 0}, Vec3{0, -1, 0}, Vec3{0, 0, -1}};
  const PlaneCylinderSection d = g::intersect(down, Cylinder{}, 0.0, 0.0);
  CAD_CHECK(d.kind == Kind::circle);
  CAD_CHECK_EXACT(d.circle.frame.origin.z, 3.0);
  CAD_CHECK_EXACT(d.circle.frame.normal.z, 1.0);
  CAD_CHECK(d.line_count == 0);
}

CAD_TEST(parallel_planes_give_lines) {
  // Radius 5 around Z; x = 3 cuts it along x = 3, y = -4 and y = 4.
  const Cylinder c{Plane{}, 5.0};
  const PlaneCylinderSection s = g::intersect(plane_x(3.0), c, 0.0, 0.0);
  CAD_CHECK(s.kind == Kind::lines);
  CAD_CHECK(s.line_count == 2);
  CAD_CHECK_EXACT(s.lines[0].origin.x, 3.0);
  CAD_CHECK_EXACT(s.lines[0].origin.y, -4.0);
  CAD_CHECK_EXACT(s.lines[0].origin.z, 0.0);
  CAD_CHECK_EXACT(s.lines[1].origin.y, 4.0);
  CAD_CHECK_EXACT(s.lines[0].dir.z, 1.0);
  CAD_CHECK_EXACT(s.lines[1].dir.z, 1.0);
  // x = -3: w = cross(Z, X) = +Y either way; the lines are ordered along w.
  const PlaneCylinderSection n = g::intersect(plane_x(-3.0), c, 0.0, 0.0);
  CAD_CHECK(n.kind == Kind::lines && n.line_count == 2);
  CAD_CHECK_EXACT(n.lines[0].origin.x, -3.0);
  CAD_CHECK_EXACT(n.lines[0].origin.y, -4.0);
  // Touching: x = 5.
  const PlaneCylinderSection t = g::intersect(plane_x(5.0), c, 0.0, 0.0);
  CAD_CHECK(t.kind == Kind::lines);
  CAD_CHECK(t.line_count == 1);
  CAD_CHECK_EXACT(t.lines[0].origin.x, 5.0);
  CAD_CHECK_EXACT(t.lines[0].origin.y, 0.0);
  // Missing: x = 6.
  const PlaneCylinderSection none = g::intersect(plane_x(6.0), c, 0.0, 0.0);
  CAD_CHECK(none.kind == Kind::none);
  CAD_CHECK(none.line_count == 0);
  // The axis is offset: radius 5 around the line x = 10, y = 0 (along Z); x = 13 gives y = -+4.
  const Cylinder off{Plane{Point3{10, 0, 7}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}, 5.0};
  const PlaneCylinderSection o = g::intersect(plane_x(13.0), off, 0.0, 0.0);
  CAD_CHECK(o.kind == Kind::lines && o.line_count == 2);
  CAD_CHECK_EXACT(o.lines[0].origin.x, 13.0);
  CAD_CHECK_EXACT(o.lines[0].origin.y, -4.0);
  CAD_CHECK_EXACT(o.lines[0].origin.z, 7.0);
}

CAD_TEST(an_oblique_plane_gives_an_ellipse) {
  // Unit cylinder around Z, cut by the plane through (0, 0, 2) with normal (0, -0.6, 0.8): cos 0.8,
  // sin 0.6. Minor semi-axis 1 along w = cross(Z, m) / 0.6 = +X; major 1 / 0.8 = 1.25.
  const Plane p{Point3{0, 0, 2}, Vec3{1, 0, 0}, Vec3{0, 0.8, 0.6}, Vec3{0, -0.6, 0.8}};
  const PlaneCylinderSection s = g::intersect(p, Cylinder{}, 0.0, 0.0);
  CAD_CHECK(s.kind == Kind::ellipse);
  CAD_CHECK_NEAR(s.ellipse.major, 1.25, 1e-15);
  CAD_CHECK_EXACT(s.ellipse.minor, 1.0);
  CAD_CHECK_NEAR(s.ellipse.frame.origin.x, 0.0, 1e-15);
  CAD_CHECK_NEAR(s.ellipse.frame.origin.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(s.ellipse.frame.origin.z, 2.0, 1e-15);
  CAD_CHECK_NEAR(s.ellipse.frame.y_dir.x, 1.0, 1e-15);  // minor axis: w
  CAD_CHECK_NEAR(s.ellipse.frame.normal.y, -0.6, 0.0);  // the plane's normal
  // Major axis along cross(w, m) = cross(X, (0, -0.6, 0.8)) = (0, -0.8, -0.6).
  CAD_CHECK_NEAR(s.ellipse.frame.x_dir.y, -0.8, 1e-15);
  CAD_CHECK_NEAR(s.ellipse.frame.x_dir.z, -0.6, 1e-15);
  // Right-handed: cross(x_dir, y_dir) = normal.
  CAD_CHECK(m::approx_equal(m::cross(s.ellipse.frame.x_dir, s.ellipse.frame.y_dir), s.ellipse.frame.normal, 1e-15));
  // The ends of the major axis are on the cylinder and on the plane.
  for (const double t : {0.0, 3.14159265358979323846}) {
    const Point3 q = g::point_at(s.ellipse, t);
    CAD_CHECK_NEAR(g::signed_distance(Cylinder{}, q), 0.0, 1e-15);
    CAD_CHECK_NEAR(g::signed_distance(p, q), 0.0, 1e-15);
  }
}

CAD_TEST(tolerances_and_nan) {
  // Normal (0.5, 0, sqrt(0.75)) against the Z axis: sn = 0.5 exactly. Strict.
  const Plane a{Point3{0, 0, 0}, Vec3{0, 1, 0}, Vec3{-std::sqrt(0.75), 0, 0.5}, Vec3{0.5, 0, std::sqrt(0.75)}};
  CAD_CHECK(g::intersect(a, Cylinder{}, 0.5, 0.0).kind == Kind::circle);
  CAD_CHECK(g::intersect(a, Cylinder{}, 0.25, 0.0).kind == Kind::ellipse);
  // Normal (sqrt(0.75), 0, 0.5): cs = 0.5 exactly. Strict.
  const Plane b{Point3{0, 0, 0}, Vec3{0, 1, 0}, Vec3{-0.5, 0, std::sqrt(0.75)}, Vec3{std::sqrt(0.75), 0, 0.5}};
  CAD_CHECK(g::intersect(b, Cylinder{}, 0.0, 0.5).kind == Kind::lines);
  CAD_CHECK(g::intersect(b, Cylinder{}, 0.0, 0.25).kind == Kind::ellipse);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(g::intersect(plane_x(nan), Cylinder{}, 0.0, 0.0).kind == Kind::none);
  CAD_CHECK(g::intersect(plane_x(0.5), Cylinder{Plane{}, nan}, 0.0, 0.0).kind == Kind::none);
  const Plane bad{Point3{0, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{nan, 0, 0}};
  CAD_CHECK(g::intersect(bad, Cylinder{}, 0.0, 0.0).kind == Kind::none);
  CAD_CHECK(g::intersect(bad, Cylinder{}, 0.0, 0.0).line_count == 0);
}

CAD_TEST(random_sections_lie_on_both_surfaces) {
  Lcg rng{49};
  int bad = 0;
  int kinds[4] = {0, 0, 0, 0};
  for (int i = 0; i < 3000; ++i) {
    const std::optional<Plane> cf = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!cf) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    const Cylinder c{*cf, r};
    // Plane normal: oblique (random), parallel to the axis (perpendicular to n), or along n.
    const Vec3 rnd{rng.uniform(), rng.uniform(), rng.uniform()};
    const std::uint64_t pick = (rng.s >> 40) % 3;
    std::optional<Vec3> nrm;
    if (pick == 0) nrm = m::normalized(rnd, 1e-3);
    if (pick == 1) nrm = m::normalized(m::cross(cf->normal, rnd), 1e-3);
    if (pick == 2) nrm = rng.uniform() < 0.0 ? -cf->normal : cf->normal;
    if (!nrm) continue;
    const Point3 through = cf->origin + Vec3{rng.uniform(), rng.uniform(), rng.uniform()} * (1.5 * r);
    const Plane p = plane(through, *nrm);
    const PlaneCylinderSection s = g::intersect(p, c, 1e-12, 1e-12);
    ++kinds[static_cast<int>(s.kind)];
    const double tol = 1e-11 * (1.0 + r + 100.0);
    auto on_both = [&](Point3 q) {
      return std::fabs(g::signed_distance(p, q)) <= tol && std::fabs(g::signed_distance(c, q)) <= tol;
    };
    if (s.kind == Kind::circle) {
      bad += pick == 2 ? 0 : 1;
      for (const double t : {0.0, 1.0, 2.5, 4.0}) bad += on_both(g::point_at(s.circle, t)) ? 0 : 1;
    } else if (s.kind == Kind::ellipse) {
      bad += pick == 0 ? 0 : 1;
      for (const double t : {0.0, 1.0, 2.5, 4.0, 5.5}) {
        const Point3 q = g::point_at(s.ellipse, t);
        // Oblique planes nearly parallel to the axis make long ellipses; scale with the major axis.
        bad += std::fabs(g::signed_distance(p, q)) <= tol * (1.0 + s.ellipse.major) &&
                       std::fabs(g::signed_distance(c, q)) <= tol * (1.0 + s.ellipse.major)
                   ? 0
                   : 1;
      }
      bad += s.ellipse.major >= s.ellipse.minor ? 0 : 1;
    } else if (s.kind == Kind::lines) {
      bad += pick == 1 ? 0 : 1;
      bad += s.line_count == 1 || s.line_count == 2 ? 0 : 1;
      for (int k = 0; k < s.line_count; ++k) {
        const Line& l = s.lines[static_cast<std::size_t>(k)];
        bad += on_both(l.origin) && on_both(g::point_at(l, 37.0)) ? 0 : 1;
      }
    } else {
      // none: only a parallel plane farther than r from the axis.
      bad += pick == 1 && std::fabs(g::signed_distance(p, cf->origin)) > r - tol ? 0 : 1;
    }
  }
  CAD_CHECK(kinds[static_cast<int>(Kind::circle)] > 500);
  CAD_CHECK(kinds[static_cast<int>(Kind::ellipse)] > 500);
  CAD_CHECK(kinds[static_cast<int>(Kind::lines)] > 300);
  CAD_CHECK(kinds[static_cast<int>(Kind::none)] > 50);
  CAD_CHECK(bad == 0);
}
