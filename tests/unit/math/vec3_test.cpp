// vec3_test.cpp — acceptance tests for T-001: Vec3 and Point3 in cad/math.
//
// Covers layout guarantees, affine typing (points vs displacements), compile-time evaluation, the
// exact formulas the task fixes for dot/cross/length (D-004 reproducibility), and the documented
// edge cases of normalized() and approx_equal().
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <type_traits>

using cad::math::Point3;
using cad::math::Vec3;

namespace {

template <class A, class B>
concept Addable = requires(A a, B b) { a + b; };
template <class A, class B>
concept Subtractable = requires(A a, B b) { a - b; };
template <class A, class B>
concept Multipliable = requires(A a, B b) { a * b; };

// Layout: plain values with no padding, so arrays of them can go to SIMD code and the C API as-is.
static_assert(std::is_trivially_copyable_v<Vec3>);
static_assert(std::is_standard_layout_v<Vec3>);
static_assert(sizeof(Vec3) == 3 * sizeof(double));
static_assert(std::is_trivially_copyable_v<Point3>);
static_assert(std::is_standard_layout_v<Point3>);
static_assert(sizeof(Point3) == 3 * sizeof(double));

// Affine typing: a point is a location, a vector is a displacement.
static_assert(Addable<Point3, Vec3>);
static_assert(Subtractable<Point3, Point3>);
static_assert(Subtractable<Point3, Vec3>);
static_assert(!Addable<Point3, Point3>);
static_assert(!Multipliable<Point3, double>);
static_assert(!Multipliable<double, Point3>);
static_assert(std::is_same_v<decltype(Point3{} - Point3{}), Vec3>);
static_assert(std::is_same_v<decltype(Point3{} + Vec3{}), Point3>);
static_assert(std::is_same_v<decltype(Point3{} - Vec3{}), Point3>);

// The arithmetic is usable at compile time.
constexpr Vec3 kX{1.0, 0.0, 0.0};
constexpr Vec3 kY{0.0, 1.0, 0.0};
static_assert(cad::math::dot(kX, kY) == 0.0);
static_assert(cad::math::cross(kX, kY).z == 1.0);
static_assert(cad::math::length_squared(Vec3{3.0, 4.0, 12.0}) == 169.0);
static_assert((Vec3{1.0, 2.0, 3.0} + Vec3{4.0, 5.0, 6.0}).y == 7.0);
static_assert((Point3{1.0, 1.0, 1.0} - Point3{0.0, 1.0, 3.0}).z == -2.0);
static_assert(cad::math::distance_squared(Point3{0.0, 0.0, 0.0}, Point3{1.0, 2.0, 2.0}) == 9.0);

Vec3 random_vec(cad_test::Rng& rng, double lo, double hi) {
  const double x = rng.uniform(lo, hi);
  const double y = rng.uniform(lo, hi);
  const double z = rng.uniform(lo, hi);
  return Vec3{x, y, z};
}

}  // namespace

CAD_TEST(default_values_are_zero) {
  constexpr Vec3 v{};
  constexpr Point3 p{};
  CAD_CHECK_EXACT(v.x, 0.0);
  CAD_CHECK_EXACT(v.y, 0.0);
  CAD_CHECK_EXACT(v.z, 0.0);
  CAD_CHECK_EXACT(p.x, 0.0);
  CAD_CHECK_EXACT(p.y, 0.0);
  CAD_CHECK_EXACT(p.z, 0.0);
}

CAD_TEST(vector_arithmetic_is_componentwise) {
  const Vec3 a{1.5, -2.0, 4.0};
  const Vec3 b{0.5, 3.0, -1.0};
  const Vec3 sum = a + b;
  const Vec3 diff = a - b;
  const Vec3 neg = -a;
  const Vec3 right = a * 2.0;
  const Vec3 left = 2.0 * a;
  const Vec3 div = a / 2.0;
  CAD_CHECK_EXACT(sum.x, 2.0);
  CAD_CHECK_EXACT(sum.y, 1.0);
  CAD_CHECK_EXACT(sum.z, 3.0);
  CAD_CHECK_EXACT(diff.x, 1.0);
  CAD_CHECK_EXACT(diff.y, -5.0);
  CAD_CHECK_EXACT(diff.z, 5.0);
  CAD_CHECK_EXACT(neg.x, -1.5);
  CAD_CHECK_EXACT(neg.y, 2.0);
  CAD_CHECK_EXACT(neg.z, -4.0);
  CAD_CHECK_EXACT(right.x, 3.0);
  CAD_CHECK_EXACT(right.y, -4.0);
  CAD_CHECK_EXACT(right.z, 8.0);
  CAD_CHECK_EXACT(left.x, right.x);
  CAD_CHECK_EXACT(left.y, right.y);
  CAD_CHECK_EXACT(left.z, right.z);
  CAD_CHECK_EXACT(div.x, 0.75);
  CAD_CHECK_EXACT(div.y, -1.0);
  CAD_CHECK_EXACT(div.z, 2.0);
}

CAD_TEST(vector_compound_assignment_matches_binary_operators) {
  Vec3 v{1.0, 2.0, 3.0};
  v += Vec3{1.0, 1.0, 1.0};
  CAD_CHECK_EXACT(v.x, 2.0);
  CAD_CHECK_EXACT(v.z, 4.0);
  v -= Vec3{0.5, 0.5, 0.5};
  CAD_CHECK_EXACT(v.y, 2.5);
  v *= 4.0;
  CAD_CHECK_EXACT(v.x, 6.0);
  v /= 2.0;
  CAD_CHECK_EXACT(v.x, 3.0);
  CAD_CHECK_EXACT(v.y, 5.0);
  CAD_CHECK_EXACT(v.z, 7.0);
  // The compound forms return the left operand, so they can be chained.
  Vec3 w{1.0, 1.0, 1.0};
  (w += Vec3{1.0, 0.0, 0.0}) *= 3.0;
  CAD_CHECK_EXACT(w.x, 6.0);
  CAD_CHECK_EXACT(w.y, 3.0);
}

CAD_TEST(dot_uses_the_fixed_left_to_right_formula) {
  CAD_CHECK_EXACT(cad::math::dot(Vec3{1.0, 2.0, 3.0}, Vec3{4.0, 5.0, 6.0}), 32.0);
  cad_test::Rng rng(1);
  for (int i = 0; i < 1000; ++i) {
    const Vec3 a = random_vec(rng, -1e3, 1e3);
    const Vec3 b = random_vec(rng, -1e3, 1e3);
    const double expected = (a.x * b.x + a.y * b.y) + a.z * b.z;
    CAD_CHECK_EXACT(cad::math::dot(a, b), expected);
  }
}

CAD_TEST(cross_uses_the_fixed_component_formula) {
  const Vec3 z = cad::math::cross(kX, kY);
  CAD_CHECK_EXACT(z.x, 0.0);
  CAD_CHECK_EXACT(z.y, 0.0);
  CAD_CHECK_EXACT(z.z, 1.0);  // right-handed
  cad_test::Rng rng(2);
  for (int i = 0; i < 1000; ++i) {
    const Vec3 a = random_vec(rng, -1e3, 1e3);
    const Vec3 b = random_vec(rng, -1e3, 1e3);
    const Vec3 c = cad::math::cross(a, b);
    CAD_CHECK_EXACT(c.x, a.y * b.z - a.z * b.y);
    CAD_CHECK_EXACT(c.y, a.z * b.x - a.x * b.z);
    CAD_CHECK_EXACT(c.z, a.x * b.y - a.y * b.x);
    // With these formulas, swapping the arguments negates the result exactly.
    const Vec3 r = cad::math::cross(b, a);
    CAD_CHECK_EXACT(r.x, -c.x);
    CAD_CHECK_EXACT(r.y, -c.y);
    CAD_CHECK_EXACT(r.z, -c.z);
  }
}

CAD_TEST(cross_is_perpendicular_and_satisfies_lagrange_identity) {
  cad_test::Rng rng(3);
  for (int i = 0; i < 1000; ++i) {
    const Vec3 a = random_vec(rng, -10.0, 10.0);
    const Vec3 b = random_vec(rng, -10.0, 10.0);
    const Vec3 c = cad::math::cross(a, b);
    // |c . a| is bounded by |a|^2 |b|; rounding leaves a few ulp of that, far below 1e-13.
    CAD_CHECK_NEAR(cad::math::dot(c, a) / (cad::math::length_squared(a) * cad::math::length(b)), 0.0,
                   1e-13);
    CAD_CHECK_NEAR(cad::math::dot(c, b) / (cad::math::length_squared(b) * cad::math::length(a)), 0.0,
                   1e-13);
    const double scale = cad::math::length_squared(a) * cad::math::length_squared(b);
    // |a x b|^2 + (a . b)^2 = |a|^2 |b|^2; each side carries a few ulp of relative error.
    const double lhs = cad::math::length_squared(c) + cad::math::dot(a, b) * cad::math::dot(a, b);
    CAD_CHECK_NEAR(lhs / scale, 1.0, 1e-13);
  }
}

CAD_TEST(length_is_sqrt_of_length_squared) {
  CAD_CHECK_EXACT(cad::math::length(Vec3{3.0, 4.0, 12.0}), 13.0);
  CAD_CHECK_EXACT(cad::math::length(Vec3{}), 0.0);
  cad_test::Rng rng(4);
  for (int i = 0; i < 1000; ++i) {
    const Vec3 v = random_vec(rng, -1e4, 1e4);
    const double ls = (v.x * v.x + v.y * v.y) + v.z * v.z;
    CAD_CHECK_EXACT(cad::math::length_squared(v), ls);
    CAD_CHECK_EXACT(cad::math::length(v), std::sqrt(ls));
  }
}

CAD_TEST(normalized_returns_unit_vector) {
  const std::optional<Vec3> u = cad::math::normalized(Vec3{3.0, 4.0, 0.0}, 1e-12);
  CAD_REQUIRE(u.has_value());
  CAD_CHECK_NEAR(u->x, 0.6, 1e-15);
  CAD_CHECK_NEAR(u->y, 0.8, 1e-15);
  CAD_CHECK_EXACT(u->z, 0.0);
  cad_test::Rng rng(5);
  for (int i = 0; i < 1000; ++i) {
    const Vec3 v = random_vec(rng, -1e3, 1e3);
    const std::optional<Vec3> n = cad::math::normalized(v, 1e-12);
    CAD_REQUIRE(n.has_value());
    // One division per component after one sqrt: a few ulp from unit length.
    CAD_CHECK_NEAR(cad::math::length(*n), 1.0, 4e-16 * 8);
    CAD_CHECK_EXACT(n->x, v.x / cad::math::length(v));
  }
}

CAD_TEST(normalized_rejects_short_and_non_finite_vectors) {
  CAD_CHECK(!cad::math::normalized(Vec3{}, 1e-12).has_value());
  CAD_CHECK(!cad::math::normalized(Vec3{1e-13, 0.0, 0.0}, 1e-12).has_value());
  // Exactly at the threshold is rejected: the rule is length <= min_length.
  CAD_CHECK(!cad::math::normalized(Vec3{0.5, 0.0, 0.0}, 0.5).has_value());
  CAD_CHECK(cad::math::normalized(Vec3{0.5, 0.0, 0.0}, 0.25).has_value());
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!cad::math::normalized(Vec3{inf, 0.0, 0.0}, 1e-12).has_value());
  CAD_CHECK(!cad::math::normalized(Vec3{1.0, nan, 0.0}, 1e-12).has_value());
  CAD_CHECK(!cad::math::normalized(Vec3{1.0, 1.0, -inf}, 1e-12).has_value());
}

CAD_TEST(vector_approx_equal_uses_distance_with_inclusive_tolerance) {
  CAD_CHECK(cad::math::approx_equal(Vec3{}, Vec3{0.5, 0.0, 0.0}, 0.5));
  CAD_CHECK(!cad::math::approx_equal(Vec3{}, Vec3{0.5, 0.0, 0.0}, 0.49));
  // Distance, not per-component: each component is within 0.6 but the distance is ~1.04.
  CAD_CHECK(!cad::math::approx_equal(Vec3{}, Vec3{0.6, 0.6, 0.6}, 0.6));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!cad::math::approx_equal(Vec3{nan, 0.0, 0.0}, Vec3{nan, 0.0, 0.0}, 1.0));
}

CAD_TEST(point_and_vector_combine_affinely) {
  const Point3 p{1.0, 2.0, 3.0};
  const Point3 q{4.0, 6.0, 3.0};
  const Vec3 d = q - p;
  CAD_CHECK_EXACT(d.x, 3.0);
  CAD_CHECK_EXACT(d.y, 4.0);
  CAD_CHECK_EXACT(d.z, 0.0);
  const Point3 back = p + d;
  CAD_CHECK_EXACT(back.x, q.x);
  CAD_CHECK_EXACT(back.y, q.y);
  CAD_CHECK_EXACT(back.z, q.z);
  const Point3 before = q - d;
  CAD_CHECK_EXACT(before.x, p.x);
  CAD_CHECK_EXACT(before.y, p.y);
  Point3 m = p;
  m += Vec3{1.0, 1.0, 1.0};
  CAD_CHECK_EXACT(m.x, 2.0);
  m -= Vec3{2.0, 0.0, 0.0};
  CAD_CHECK_EXACT(m.x, 0.0);
  CAD_CHECK_EXACT(m.y, 3.0);
  CAD_CHECK_EXACT(m.z, 4.0);
}

CAD_TEST(point_distance_and_approx_equal) {
  const Point3 p{1.0, 2.0, 3.0};
  const Point3 q{4.0, 6.0, 15.0};
  CAD_CHECK_EXACT(cad::math::distance_squared(p, q), 169.0);
  CAD_CHECK_EXACT(cad::math::distance(p, q), 13.0);
  CAD_CHECK_EXACT(cad::math::distance(p, q), cad::math::length(q - p));
  CAD_CHECK(cad::math::approx_equal(p, Point3{1.0, 2.0, 3.25}, 0.25));
  CAD_CHECK(!cad::math::approx_equal(p, Point3{1.0, 2.0, 3.25}, 0.24));
}
