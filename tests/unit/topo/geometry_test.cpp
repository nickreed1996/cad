// geometry_test.cpp — acceptance tests for T-058: curve and surface lookup in cad/topo/geometry.hpp.
//
// - every kind dispatches to the right array and the right element: results are bit-identical to
//   calling the geom function directly on that element;
// - kind none gives NaN;
// - in_range for curve and surface references.
#include "cad/topo/geometry.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>

namespace t = cad::topo;
namespace g = cad::geom;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

bool same(double a, double b) { return !(a < b) && !(a > b) && !std::isnan(a) && !std::isnan(b); }
bool same(Point3 a, Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }
bool same(Vec3 a, Vec3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

g::Plane frame(double k) {
  return *g::make_plane(Point3{k, 2 * k, -k}, Vec3{0.3, -0.2 + k * 0.01, 1.0}, Vec3{1, 0.5, 0}, 1e-9);
}

// Two of every kind, so index 1 must pick the second element.
t::Body body() {
  t::Body b;
  for (int i = 0; i < 2; ++i) {
    const double k = 1.0 + i;
    t::add_surface(b, frame(k));
    t::add_surface(b, g::Cylinder{frame(k + 0.1), 2.0 + k});
    t::add_surface(b, g::Cone{frame(k + 0.2), 1.0 + k, 0.3 + 0.1 * k});
    t::add_surface(b, g::Sphere{frame(k + 0.3), 3.0 + k});
    t::add_surface(b, g::Torus{frame(k + 0.4), 5.0 + k, 1.0 + 0.5 * k});
    t::add_curve(b, g::Line{Point3{k, -k, 0.5 * k}, Vec3{0.2, 1.0 + k, -0.3}});
    t::add_curve(b, g::Circle{frame(k + 0.5), 4.0 + k});
    t::add_curve(b, g::Ellipse{frame(k + 0.6), 6.0 + k, 2.0 + k});
  }
  return b;
}

}  // namespace

static_assert(noexcept(t::curve_point(t::Body{}, t::CurveRef{}, 0.0)));
static_assert(noexcept(t::surface_distance(t::Body{}, t::SurfaceRef{}, Point3{})));
static_assert(noexcept(t::in_range(t::Body{}, t::CurveRef{})));

CAD_TEST(curves_dispatch) {
  const t::Body b = body();
  const double ts[3] = {-1.25, 0.7, 4.0};
  for (std::uint32_t i = 0; i < 2; ++i)
    for (const double s : ts) {
      CAD_CHECK(same(t::curve_point(b, t::CurveRef{t::CurveKind::line, i}, s), g::point_at(b.lines[i], s)));
      CAD_CHECK(same(t::curve_point(b, t::CurveRef{t::CurveKind::circle, i}, s), g::point_at(b.circles[i], s)));
      CAD_CHECK(same(t::curve_point(b, t::CurveRef{t::CurveKind::ellipse, i}, s), g::point_at(b.ellipses[i], s)));
      CAD_CHECK(same(t::curve_derivative(b, t::CurveRef{t::CurveKind::line, i}, s), g::derivative(b.lines[i])));
      CAD_CHECK(same(t::curve_derivative(b, t::CurveRef{t::CurveKind::circle, i}, s), g::derivative(b.circles[i], s)));
      CAD_CHECK(same(t::curve_derivative(b, t::CurveRef{t::CurveKind::ellipse, i}, s), g::derivative(b.ellipses[i], s)));
    }
  // Element 1 differs from element 0 (so a lookup that ignores the index fails).
  CAD_CHECK(!same(t::curve_point(b, t::CurveRef{t::CurveKind::circle, 1}, 0.7), g::point_at(b.circles[0], 0.7)));
}

CAD_TEST(surfaces_dispatch) {
  const t::Body b = body();
  const Point3 qs[3] = {Point3{0.5, -3, 2}, Point3{10, 4, -7}, Point3{-2, 8, 1}};
  for (std::uint32_t i = 0; i < 2; ++i)
    for (const Point3 q : qs) {
      const double dp = g::signed_distance(b.planes[i], q);
      const double dc = g::signed_distance(b.cylinders[i], q);
      const double dk = g::signed_distance(b.cones[i], q);
      const double ds = g::signed_distance(b.spheres[i], q);
      const double dt = g::signed_distance(b.tori[i], q);
      CAD_CHECK(same(t::surface_signed_distance(b, t::SurfaceRef{t::SurfaceKind::plane, i}, q), dp));
      CAD_CHECK(same(t::surface_signed_distance(b, t::SurfaceRef{t::SurfaceKind::cylinder, i}, q), dc));
      CAD_CHECK(same(t::surface_signed_distance(b, t::SurfaceRef{t::SurfaceKind::cone, i}, q), dk));
      CAD_CHECK(same(t::surface_signed_distance(b, t::SurfaceRef{t::SurfaceKind::sphere, i}, q), ds));
      CAD_CHECK(same(t::surface_signed_distance(b, t::SurfaceRef{t::SurfaceKind::torus, i}, q), dt));
      CAD_CHECK(same(t::surface_distance(b, t::SurfaceRef{t::SurfaceKind::plane, i}, q), std::fabs(dp)));
      CAD_CHECK(same(t::surface_distance(b, t::SurfaceRef{t::SurfaceKind::cylinder, i}, q), std::fabs(dc)));
      CAD_CHECK(same(t::surface_distance(b, t::SurfaceRef{t::SurfaceKind::cone, i}, q), std::fabs(dk)));
      CAD_CHECK(same(t::surface_distance(b, t::SurfaceRef{t::SurfaceKind::sphere, i}, q), std::fabs(ds)));
      CAD_CHECK(same(t::surface_distance(b, t::SurfaceRef{t::SurfaceKind::torus, i}, q), std::fabs(dt)));
    }
  // Some of those signed distances are negative (so a missing fabs is seen).
  int negative = 0;
  for (std::uint32_t i = 0; i < 2; ++i)
    for (const Point3 q : qs) negative += g::signed_distance(b.spheres[i], q) < 0.0 ? 1 : 0;
  for (std::uint32_t i = 0; i < 2; ++i)
    for (const Point3 q : qs) negative += g::signed_distance(b.planes[i], q) < 0.0 ? 1 : 0;
  CAD_CHECK(negative > 0);
}

CAD_TEST(none_is_nan) {
  const t::Body b = body();
  const Point3 p = t::curve_point(b, t::CurveRef{}, 0.5);
  CAD_CHECK(std::isnan(p.x) && std::isnan(p.y) && std::isnan(p.z));
  const Vec3 d = t::curve_derivative(b, t::CurveRef{}, 0.5);
  CAD_CHECK(std::isnan(d.x) && std::isnan(d.y) && std::isnan(d.z));
  CAD_CHECK(std::isnan(t::surface_signed_distance(b, t::SurfaceRef{}, Point3{1, 2, 3})));
  CAD_CHECK(std::isnan(t::surface_distance(b, t::SurfaceRef{}, Point3{1, 2, 3})));
  // kind none with a valid-looking index is still none.
  CAD_CHECK(std::isnan(t::surface_distance(b, t::SurfaceRef{t::SurfaceKind::none, 0}, Point3{1, 2, 3})));
  CAD_CHECK(std::isnan(t::curve_point(b, t::CurveRef{t::CurveKind::none, 0}, 0.0).x));
}

CAD_TEST(refs_in_range) {
  const t::Body b = body();
  t::Body small;
  t::add_surface(small, g::Plane{});
  t::add_curve(small, g::Circle{g::Plane{}, 1.0});
  CAD_CHECK(t::in_range(small, t::SurfaceRef{t::SurfaceKind::plane, 0}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{t::SurfaceKind::plane, 1}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{t::SurfaceKind::cylinder, 0}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{t::SurfaceKind::cone, 0}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{t::SurfaceKind::sphere, 0}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{t::SurfaceKind::torus, 0}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{t::SurfaceKind::none, 0}));
  CAD_CHECK(!t::in_range(small, t::SurfaceRef{}));
  CAD_CHECK(t::in_range(small, t::CurveRef{t::CurveKind::circle, 0}));
  CAD_CHECK(!t::in_range(small, t::CurveRef{t::CurveKind::circle, 1}));
  CAD_CHECK(!t::in_range(small, t::CurveRef{t::CurveKind::line, 0}));
  CAD_CHECK(!t::in_range(small, t::CurveRef{t::CurveKind::ellipse, 0}));
  CAD_CHECK(!t::in_range(small, t::CurveRef{t::CurveKind::none, 0}));
  CAD_CHECK(!t::in_range(small, t::CurveRef{}));
  for (std::uint32_t i = 0; i < 3; ++i) {
    const bool want = i < 2;
    CAD_CHECK(t::in_range(b, t::SurfaceRef{t::SurfaceKind::cylinder, i}) == want);
    CAD_CHECK(t::in_range(b, t::SurfaceRef{t::SurfaceKind::cone, i}) == want);
    CAD_CHECK(t::in_range(b, t::SurfaceRef{t::SurfaceKind::sphere, i}) == want);
    CAD_CHECK(t::in_range(b, t::SurfaceRef{t::SurfaceKind::torus, i}) == want);
    CAD_CHECK(t::in_range(b, t::SurfaceRef{t::SurfaceKind::plane, i}) == want);
    CAD_CHECK(t::in_range(b, t::CurveRef{t::CurveKind::line, i}) == want);
    CAD_CHECK(t::in_range(b, t::CurveRef{t::CurveKind::ellipse, i}) == want);
  }
  // Arrays of different sizes: 3 lines, 1 ellipse.
  t::Body mixed;
  for (int i = 0; i < 3; ++i) t::add_curve(mixed, g::Line{});
  t::add_curve(mixed, g::Ellipse{});
  CAD_CHECK(t::in_range(mixed, t::CurveRef{t::CurveKind::line, 2}));
  CAD_CHECK(!t::in_range(mixed, t::CurveRef{t::CurveKind::ellipse, 2}));
  CAD_CHECK(!t::in_range(mixed, t::CurveRef{t::CurveKind::ellipse, 1}));
}
