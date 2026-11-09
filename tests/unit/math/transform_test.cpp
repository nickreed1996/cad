// transform_test.cpp — acceptance tests for T-011: affine transforms in cad/math/transform.hpp.
//
// Checks the fixed formulas exactly (D-004) — apply, compose, inverse, and Rodrigues' rotation
// matrix entry by entry — plus the geometric properties with stated tolerances.
#include "cad/math/mat3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <type_traits>

using cad::math::Mat3;
using cad::math::Point3;
using cad::math::Transform;
using cad::math::Vec3;
namespace m = cad::math;

namespace {

static_assert(std::is_trivially_copyable_v<Transform>);
static_assert(sizeof(Transform) == 12 * sizeof(double));

Vec3 random_vec(cad_test::Rng& rng, double lo, double hi) {
  const double x = rng.uniform(lo, hi);
  const double y = rng.uniform(lo, hi);
  const double z = rng.uniform(lo, hi);
  return Vec3{x, y, z};
}

Vec3 random_unit(cad_test::Rng& rng) {
  for (;;) {
    const std::optional<Vec3> u = m::normalized(random_vec(rng, -1.0, 1.0), 0.1);
    if (u) return *u;
  }
}

Transform random_transform(cad_test::Rng& rng) {
  Transform t = m::rotation(random_unit(rng), rng.uniform(-3.0, 3.0));
  t.translation = random_vec(rng, -100.0, 100.0);
  return t;
}

}  // namespace

CAD_TEST(default_is_identity) {
  const Transform t{};
  const Point3 p{1.5, -2.0, 3.0};
  const Point3 q = m::apply(t, p);
  CAD_CHECK_EXACT(q.x, p.x);
  CAD_CHECK_EXACT(q.y, p.y);
  CAD_CHECK_EXACT(q.z, p.z);
}

CAD_TEST(apply_uses_linear_then_translation) {
  cad_test::Rng rng(90);
  for (int n = 0; n < 1000; ++n) {
    const Transform t = random_transform(rng);
    const Point3 p = Point3{} + random_vec(rng, -50.0, 50.0);
    const Vec3 v = random_vec(rng, -50.0, 50.0);
    const Vec3 lp = t.linear * Vec3{p.x, p.y, p.z};
    const Point3 q = m::apply(t, p);
    CAD_CHECK_EXACT(q.x, lp.x + t.translation.x);
    CAD_CHECK_EXACT(q.y, lp.y + t.translation.y);
    CAD_CHECK_EXACT(q.z, lp.z + t.translation.z);
    // Vectors are displacements: no translation.
    const Vec3 w = m::apply(t, v);
    const Vec3 lv = t.linear * v;
    CAD_CHECK_EXACT(w.x, lv.x);
    CAD_CHECK_EXACT(w.y, lv.y);
    CAD_CHECK_EXACT(w.z, lv.z);
  }
}

CAD_TEST(translation_moves_points_not_vectors) {
  const Transform t = m::translation(Vec3{1.0, 2.0, 3.0});
  const Point3 q = m::apply(t, Point3{10.0, 10.0, 10.0});
  CAD_CHECK_EXACT(q.x, 11.0);
  CAD_CHECK_EXACT(q.y, 12.0);
  CAD_CHECK_EXACT(q.z, 13.0);
  const Vec3 v = m::apply(t, Vec3{5.0, 0.0, 0.0});
  CAD_CHECK_EXACT(v.x, 5.0);
  CAD_CHECK_EXACT(v.y, 0.0);
}

CAD_TEST(rotation_matrix_uses_fixed_rodrigues_formula) {
  cad_test::Rng rng(91);
  for (int n = 0; n < 1000; ++n) {
    const Vec3 a = random_unit(rng);
    const double angle = rng.uniform(-7.0, 7.0);
    const Transform r = m::rotation(a, angle);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const double t = 1.0 - c;
    const double x = a.x, y = a.y, z = a.z;
    CAD_CHECK_EXACT(r.linear.m[0][0], t * x * x + c);
    CAD_CHECK_EXACT(r.linear.m[0][1], t * x * y - s * z);
    CAD_CHECK_EXACT(r.linear.m[0][2], t * x * z + s * y);
    CAD_CHECK_EXACT(r.linear.m[1][0], t * x * y + s * z);
    CAD_CHECK_EXACT(r.linear.m[1][1], t * y * y + c);
    CAD_CHECK_EXACT(r.linear.m[1][2], t * y * z - s * x);
    CAD_CHECK_EXACT(r.linear.m[2][0], t * x * z - s * y);
    CAD_CHECK_EXACT(r.linear.m[2][1], t * y * z + s * x);
    CAD_CHECK_EXACT(r.linear.m[2][2], t * z * z + c);
    CAD_CHECK_EXACT(r.translation.x, 0.0);
    CAD_CHECK_EXACT(r.translation.y, 0.0);
    CAD_CHECK_EXACT(r.translation.z, 0.0);
  }
}

CAD_TEST(rotation_geometry) {
  // A quarter turn about +z takes +x to +y (right-hand rule). cos(pi/2) is about 6e-17, not 0.
  const Transform q = m::rotation(Vec3{0.0, 0.0, 1.0}, std::numbers::pi / 2.0);
  const Vec3 v = m::apply(q, Vec3{1.0, 0.0, 0.0});
  CAD_CHECK_NEAR(v.x, 0.0, 1e-15);
  CAD_CHECK_NEAR(v.y, 1.0, 1e-15);
  CAD_CHECK_NEAR(v.z, 0.0, 1e-15);
  cad_test::Rng rng(92);
  for (int n = 0; n < 1000; ++n) {
    const Transform r = m::rotation(random_unit(rng), rng.uniform(-7.0, 7.0));
    const Vec3 w = random_vec(rng, -10.0, 10.0);
    // A rotation keeps lengths and has determinant 1; a few ulp of rounding per entry.
    CAD_CHECK_NEAR(m::length(m::apply(r, w)), m::length(w), 1e-13);
    CAD_CHECK_NEAR(m::determinant(r.linear), 1.0, 1e-14);
    // Its inverse is its transpose.
    CAD_CHECK(m::approx_equal(r.linear * m::transpose(r.linear), Mat3::identity(), 1e-15 * 8));
  }
}

CAD_TEST(compose_uses_fixed_formula_and_applies_b_first) {
  cad_test::Rng rng(93);
  for (int n = 0; n < 1000; ++n) {
    const Transform a = random_transform(rng);
    const Transform b = random_transform(rng);
    const Transform ab = m::compose(a, b);
    const Mat3 lin = a.linear * b.linear;
    const Vec3 tr = a.linear * b.translation + a.translation;
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t j = 0; j < 3; ++j) CAD_CHECK_EXACT(ab.linear.m[i][j], lin.m[i][j]);
    CAD_CHECK_EXACT(ab.translation.x, tr.x);
    CAD_CHECK_EXACT(ab.translation.y, tr.y);
    CAD_CHECK_EXACT(ab.translation.z, tr.z);
    // Applying the composition is applying b, then a (up to rounding).
    const Point3 p = Point3{} + random_vec(rng, -10.0, 10.0);
    CAD_CHECK(m::approx_equal(m::apply(ab, p), m::apply(a, m::apply(b, p)), 1e-11));
  }
}

CAD_TEST(inverse_undoes_the_transform) {
  cad_test::Rng rng(94);
  for (int n = 0; n < 1000; ++n) {
    const Transform t = random_transform(rng);
    const std::optional<Transform> inv = m::inverse(t, 1e-12);
    CAD_REQUIRE(inv.has_value());
    // Fixed formula: linear = inverse(t.linear), translation = -(inverse(t.linear) * t.translation).
    const std::optional<Mat3> li = m::inverse(t.linear, 1e-12);
    CAD_REQUIRE(li.has_value());
    const Vec3 tr = -(*li * t.translation);
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t j = 0; j < 3; ++j) CAD_CHECK_EXACT(inv->linear.m[i][j], li->m[i][j]);
    CAD_CHECK_EXACT(inv->translation.x, tr.x);
    CAD_CHECK_EXACT(inv->translation.y, tr.y);
    CAD_CHECK_EXACT(inv->translation.z, tr.z);
    const Point3 p = Point3{} + random_vec(rng, -10.0, 10.0);
    CAD_CHECK(m::approx_equal(m::apply(*inv, m::apply(t, p)), p, 1e-11));
    CAD_CHECK(m::approx_equal(m::compose(*inv, t), Transform{}, 1e-11));
  }
  Transform flat{};
  flat.linear.m[2][2] = 0.0;  // collapses z: not invertible
  CAD_CHECK(!m::inverse(flat, 1e-12).has_value());
}

CAD_TEST(approx_equal_checks_both_parts) {
  Transform a{};
  Transform b{};
  b.translation.y = 0.25;
  CAD_CHECK(m::approx_equal(a, b, 0.25));
  CAD_CHECK(!m::approx_equal(a, b, 0.24));
  b = Transform{};
  b.linear.m[0][1] = 0.25;
  CAD_CHECK(m::approx_equal(a, b, 0.25));
  CAD_CHECK(!m::approx_equal(a, b, 0.24));
}
