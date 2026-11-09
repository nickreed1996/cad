// vec2_test.cpp — acceptance tests for T-003: Vec2 and Point2 in cad/math (2D sketch plane).
//
// Same shape as vec3_test.cpp: layout, affine typing, compile-time use, fixed formulas (D-004), and
// the edge cases of normalized() and approx_equal(). Adds the 2D cross product and perpendicular.
#include "cad/math/point2.hpp"
#include "cad/math/vec2.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <type_traits>

using cad::math::Point2;
using cad::math::Vec2;

namespace {

template <class A, class B>
concept Addable = requires(A a, B b) { a + b; };
template <class A, class B>
concept Subtractable = requires(A a, B b) { a - b; };
template <class A, class B>
concept Multipliable = requires(A a, B b) { a * b; };

static_assert(std::is_trivially_copyable_v<Vec2>);
static_assert(std::is_standard_layout_v<Vec2>);
static_assert(sizeof(Vec2) == 2 * sizeof(double));
static_assert(std::is_trivially_copyable_v<Point2>);
static_assert(std::is_standard_layout_v<Point2>);
static_assert(sizeof(Point2) == 2 * sizeof(double));

static_assert(Addable<Point2, Vec2>);
static_assert(Subtractable<Point2, Point2>);
static_assert(Subtractable<Point2, Vec2>);
static_assert(!Addable<Point2, Point2>);
static_assert(!Multipliable<Point2, double>);
static_assert(!Multipliable<double, Point2>);
static_assert(std::is_same_v<decltype(Point2{} - Point2{}), Vec2>);
static_assert(std::is_same_v<decltype(Point2{} + Vec2{}), Point2>);
static_assert(std::is_same_v<decltype(Point2{} - Vec2{}), Point2>);
static_assert(std::is_same_v<decltype(cad::math::cross(Vec2{}, Vec2{})), double>);

static_assert(cad::math::dot(Vec2{1.0, 2.0}, Vec2{3.0, 4.0}) == 11.0);
static_assert(cad::math::cross(Vec2{1.0, 0.0}, Vec2{0.0, 1.0}) == 1.0);
static_assert(cad::math::perp(Vec2{1.0, 0.0}).y == 1.0);
static_assert(cad::math::length_squared(Vec2{3.0, 4.0}) == 25.0);
static_assert((Point2{1.0, 1.0} - Point2{0.0, 3.0}).y == -2.0);
static_assert(cad::math::distance_squared(Point2{0.0, 0.0}, Point2{3.0, 4.0}) == 25.0);

Vec2 random_vec(cad_test::Rng& rng, double lo, double hi) {
  const double x = rng.uniform(lo, hi);
  const double y = rng.uniform(lo, hi);
  return Vec2{x, y};
}

}  // namespace

CAD_TEST(default_values_are_zero) {
  constexpr Vec2 v{};
  constexpr Point2 p{};
  CAD_CHECK_EXACT(v.x, 0.0);
  CAD_CHECK_EXACT(v.y, 0.0);
  CAD_CHECK_EXACT(p.x, 0.0);
  CAD_CHECK_EXACT(p.y, 0.0);
}

CAD_TEST(vector_arithmetic_is_componentwise) {
  const Vec2 a{1.5, -2.0};
  const Vec2 b{0.5, 3.0};
  const Vec2 sum = a + b;
  const Vec2 diff = a - b;
  const Vec2 neg = -a;
  const Vec2 right = a * 2.0;
  const Vec2 left = 2.0 * a;
  const Vec2 div = a / 2.0;
  CAD_CHECK_EXACT(sum.x, 2.0);
  CAD_CHECK_EXACT(sum.y, 1.0);
  CAD_CHECK_EXACT(diff.x, 1.0);
  CAD_CHECK_EXACT(diff.y, -5.0);
  CAD_CHECK_EXACT(neg.x, -1.5);
  CAD_CHECK_EXACT(neg.y, 2.0);
  CAD_CHECK_EXACT(right.x, 3.0);
  CAD_CHECK_EXACT(right.y, -4.0);
  CAD_CHECK_EXACT(left.x, right.x);
  CAD_CHECK_EXACT(left.y, right.y);
  CAD_CHECK_EXACT(div.x, 0.75);
  CAD_CHECK_EXACT(div.y, -1.0);
}

CAD_TEST(vector_compound_assignment_matches_binary_operators) {
  Vec2 v{1.0, 2.0};
  v += Vec2{1.0, 1.0};
  v -= Vec2{0.5, 0.5};
  v *= 4.0;
  v /= 2.0;
  CAD_CHECK_EXACT(v.x, 3.0);
  CAD_CHECK_EXACT(v.y, 5.0);
  Vec2 w{1.0, 1.0};
  (w += Vec2{1.0, 0.0}) *= 3.0;
  CAD_CHECK_EXACT(w.x, 6.0);
  CAD_CHECK_EXACT(w.y, 3.0);
}

CAD_TEST(dot_and_cross_use_fixed_formulas) {
  cad_test::Rng rng(20);
  for (int i = 0; i < 1000; ++i) {
    const Vec2 a = random_vec(rng, -1e3, 1e3);
    const Vec2 b = random_vec(rng, -1e3, 1e3);
    CAD_CHECK_EXACT(cad::math::dot(a, b), a.x * b.x + a.y * b.y);
    CAD_CHECK_EXACT(cad::math::cross(a, b), a.x * b.y - a.y * b.x);
    CAD_CHECK_EXACT(cad::math::cross(b, a), -cad::math::cross(a, b));
  }
}

CAD_TEST(perp_rotates_counterclockwise_by_90_degrees) {
  const Vec2 p = cad::math::perp(Vec2{2.0, 3.0});
  CAD_CHECK_EXACT(p.x, -3.0);
  CAD_CHECK_EXACT(p.y, 2.0);
  cad_test::Rng rng(21);
  for (int i = 0; i < 1000; ++i) {
    const Vec2 a = random_vec(rng, -1e3, 1e3);
    const Vec2 q = cad::math::perp(a);
    // a.x * -a.y + a.y * a.x: the two products are equal and opposite, so the sum is exactly +0.
    CAD_CHECK_EXACT(cad::math::dot(a, q), 0.0);
    // a.x * a.x - a.y * -a.y is the same arithmetic as length_squared.
    CAD_CHECK_EXACT(cad::math::cross(a, q), cad::math::length_squared(a));
  }
}

CAD_TEST(length_is_sqrt_of_length_squared) {
  CAD_CHECK_EXACT(cad::math::length(Vec2{3.0, 4.0}), 5.0);
  CAD_CHECK_EXACT(cad::math::length(Vec2{}), 0.0);
  cad_test::Rng rng(22);
  for (int i = 0; i < 1000; ++i) {
    const Vec2 v = random_vec(rng, -1e4, 1e4);
    const double ls = v.x * v.x + v.y * v.y;
    CAD_CHECK_EXACT(cad::math::length_squared(v), ls);
    CAD_CHECK_EXACT(cad::math::length(v), std::sqrt(ls));
  }
}

CAD_TEST(normalized_returns_unit_vector_or_nothing) {
  const std::optional<Vec2> u = cad::math::normalized(Vec2{3.0, 4.0}, 1e-12);
  CAD_REQUIRE(u.has_value());
  CAD_CHECK_NEAR(u->x, 0.6, 1e-15);
  CAD_CHECK_NEAR(u->y, 0.8, 1e-15);
  cad_test::Rng rng(23);
  for (int i = 0; i < 1000; ++i) {
    const Vec2 v = random_vec(rng, -1e3, 1e3);
    const std::optional<Vec2> n = cad::math::normalized(v, 1e-12);
    CAD_REQUIRE(n.has_value());
    // One sqrt then one division per component: a few ulp from unit length.
    CAD_CHECK_NEAR(cad::math::length(*n), 1.0, 3.2e-15);
    CAD_CHECK_EXACT(n->y, v.y / cad::math::length(v));
  }
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!cad::math::normalized(Vec2{}, 1e-12).has_value());
  CAD_CHECK(!cad::math::normalized(Vec2{0.5, 0.0}, 0.5).has_value());  // length <= min_length
  CAD_CHECK(cad::math::normalized(Vec2{0.5, 0.0}, 0.25).has_value());
  CAD_CHECK(!cad::math::normalized(Vec2{inf, 0.0}, 1e-12).has_value());
  CAD_CHECK(!cad::math::normalized(Vec2{nan, 1.0}, 1e-12).has_value());
}

CAD_TEST(approx_equal_uses_distance_with_inclusive_tolerance) {
  CAD_CHECK(cad::math::approx_equal(Vec2{}, Vec2{0.5, 0.0}, 0.5));
  CAD_CHECK(!cad::math::approx_equal(Vec2{}, Vec2{0.5, 0.0}, 0.49));
  CAD_CHECK(!cad::math::approx_equal(Vec2{}, Vec2{0.6, 0.6}, 0.6));
  CAD_CHECK(cad::math::approx_equal(Point2{1.0, 2.0}, Point2{1.0, 2.25}, 0.25));
  CAD_CHECK(!cad::math::approx_equal(Point2{1.0, 2.0}, Point2{1.0, 2.25}, 0.24));
}

CAD_TEST(point_and_vector_combine_affinely) {
  const Point2 p{1.0, 2.0};
  const Point2 q{4.0, 6.0};
  const Vec2 d = q - p;
  CAD_CHECK_EXACT(d.x, 3.0);
  CAD_CHECK_EXACT(d.y, 4.0);
  const Point2 back = p + d;
  CAD_CHECK_EXACT(back.x, q.x);
  CAD_CHECK_EXACT(back.y, q.y);
  const Point2 before = q - d;
  CAD_CHECK_EXACT(before.x, p.x);
  CAD_CHECK_EXACT(before.y, p.y);
  Point2 m = p;
  m += Vec2{1.0, 1.0};
  m -= Vec2{2.0, 0.0};
  CAD_CHECK_EXACT(m.x, 0.0);
  CAD_CHECK_EXACT(m.y, 3.0);
  CAD_CHECK_EXACT(cad::math::distance_squared(p, q), 25.0);
  CAD_CHECK_EXACT(cad::math::distance(p, q), 5.0);
}
