// scalar_test.cpp — acceptance tests for T-002: scalar helpers in cad/math/scalar.hpp.
//
// Checks the constants against std::numbers, the fixed formulas (D-004) with CAD_CHECK_EXACT, and
// the documented NaN and boundary behaviour of every function.
#include "cad/math/scalar.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <limits>
#include <numbers>

namespace m = cad::math;

namespace {

// Compile-time use.
static_assert(m::kPi == std::numbers::pi);
static_assert(m::kTwoPi == 2.0 * std::numbers::pi);
static_assert(m::kHalfPi == 0.5 * std::numbers::pi);
static_assert(m::square(3.0) == 9.0);
static_assert(m::clamp(5.0, 0.0, 1.0) == 1.0);
static_assert(m::lerp(2.0, 4.0, 0.5) == 3.0);
static_assert(m::sign(-1.0, 0.5) == -1);
static_assert(m::radians(0.0) == 0.0);

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

}  // namespace

CAD_TEST(radians_and_degrees_use_fixed_formulas) {
  cad_test::Rng rng(10);
  for (int i = 0; i < 1000; ++i) {
    const double x = rng.uniform(-720.0, 720.0);
    CAD_CHECK_EXACT(m::radians(x), x * (std::numbers::pi / 180.0));
    CAD_CHECK_EXACT(m::degrees(x), x * (180.0 / std::numbers::pi));
  }
  // One rounding in the constant and one in the product: within a couple of ulp of pi.
  CAD_CHECK_NEAR(m::radians(180.0), std::numbers::pi, 1e-15);
  CAD_CHECK_NEAR(m::degrees(std::numbers::pi), 180.0, 1e-13);
}

CAD_TEST(square_multiplies) {
  CAD_CHECK_EXACT(m::square(-1.5), 2.25);
  CAD_CHECK_EXACT(m::square(0.1), 0.1 * 0.1);
}

CAD_TEST(clamp_limits_and_passes_nan_through) {
  CAD_CHECK_EXACT(m::clamp(-2.0, -1.0, 1.0), -1.0);
  CAD_CHECK_EXACT(m::clamp(2.0, -1.0, 1.0), 1.0);
  CAD_CHECK_EXACT(m::clamp(0.25, -1.0, 1.0), 0.25);
  CAD_CHECK_EXACT(m::clamp(1.0, -1.0, 1.0), 1.0);
  CAD_CHECK(std::isnan(m::clamp(kNan, -1.0, 1.0)));
  CAD_CHECK_EXACT(m::clamp(kInf, -1.0, 1.0), 1.0);
  CAD_CHECK_EXACT(m::clamp(-kInf, -1.0, 1.0), -1.0);
}

CAD_TEST(lerp_uses_a_plus_t_times_difference) {
  CAD_CHECK_EXACT(m::lerp(1.0, 3.0, 0.0), 1.0);
  CAD_CHECK_EXACT(m::lerp(1.0, 3.0, 1.0), 3.0);
  CAD_CHECK_EXACT(m::lerp(1.0, 3.0, 2.0), 5.0);  // extrapolates, no clamping
  cad_test::Rng rng(11);
  for (int i = 0; i < 1000; ++i) {
    const double a = rng.uniform(-100.0, 100.0);
    const double b = rng.uniform(-100.0, 100.0);
    const double t = rng.uniform(-1.0, 2.0);
    CAD_CHECK_EXACT(m::lerp(a, b, t), a + t * (b - a));
  }
}

CAD_TEST(sign_has_a_dead_zone_of_tol) {
  CAD_CHECK(m::sign(1.0, 0.1) == 1);
  CAD_CHECK(m::sign(-1.0, 0.1) == -1);
  CAD_CHECK(m::sign(0.05, 0.1) == 0);
  CAD_CHECK(m::sign(-0.05, 0.1) == 0);
  CAD_CHECK(m::sign(0.1, 0.1) == 0);   // boundary is inside the dead zone
  CAD_CHECK(m::sign(-0.1, 0.1) == 0);
  CAD_CHECK(m::sign(1e-300, 0.0) == 1);
  CAD_CHECK(m::sign(0.0, 0.0) == 0);
  CAD_CHECK(m::sign(-0.0, 0.0) == 0);
  CAD_CHECK(m::sign(kNan, 0.1) == 0);
  CAD_CHECK(m::sign(kInf, 0.1) == 1);
}

CAD_TEST(approx_equal_and_approx_zero_are_inclusive) {
  CAD_CHECK(m::approx_equal(1.0, 1.5, 0.5));
  CAD_CHECK(!m::approx_equal(1.0, 1.5, 0.49));
  CAD_CHECK(m::approx_equal(-2.0, -2.0, 0.0));
  CAD_CHECK(!m::approx_equal(kNan, kNan, 1.0));
  CAD_CHECK(!m::approx_equal(kInf, kInf, 1.0));  // inf - inf is NaN
  CAD_CHECK(m::approx_zero(0.25, 0.25));
  CAD_CHECK(m::approx_zero(-0.25, 0.25));
  CAD_CHECK(!m::approx_zero(0.26, 0.25));
  CAD_CHECK(!m::approx_zero(kNan, 1.0));
}
