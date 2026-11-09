// scalar.hpp — angle constants and small scalar helpers that all later geometry code uses.
//
// Two rules the whole kernel depends on live here (AGENTS.md rules 3 and 4):
//   * Tolerances are always explicit parameters. There is no global epsilon and no default
//     tolerance argument, so every call site states how far apart two values may be. A tolerance
//     is an absolute distance in the unit of the quantities compared; callers with a scale
//     (a model in millimetres, an angle in radians) pass a tolerance appropriate to that scale.
//   * The formulas are fixed exactly, including the order of the operations, so the same input
//     gives bit-identical output in every build and at any thread count (docs/decisions/D-004).
//     Do not "simplify" one: degrees(x) is x * (180.0 / pi), not x / (pi / 180.0), and lerp is
//     a + t * (b - a), not mix in another association order. Either rewrite changes low bits.
//     The build adds -ffp-contract=off so the compiler cannot fold these into an FMA.
//
// Every function is constexpr, noexcept and reads only its arguments, so all of them are
// trivially thread-safe and usable in constant expressions. Comparisons use < and > only, never
// ==, because library code is built with -Wfloat-equal (AGENTS.md rule 4).
//
// NaN handling is deliberate and differs per function: clamp passes NaN through (a NaN coordinate
// stays visible), sign reports NaN as 0 (a NaN angle is not a direction). The approx_* helpers
// return false for NaN, so an unknown value never compares equal to anything, including itself.
#pragma once

#include <cmath>
#include <numbers>

namespace cad::math {

// pi, 2*pi and pi/2, taken straight from std::numbers so every constant has the same source and
// the same value as the compiler's own libm view of pi.
inline constexpr double kPi = std::numbers::pi;
inline constexpr double kTwoPi = 2.0 * std::numbers::pi;
inline constexpr double kHalfPi = 0.5 * std::numbers::pi;

// Converts an angle from degrees to radians.
// In: degrees, in degrees (any value; no range reduction is applied).
// Out: degrees * (pi / 180.0), in radians. Exactly one rounding in the constant and one in the
// product, in that order. Inf maps to Inf, NaN to NaN, -0.0 to -0.0.
// The factor is parenthesized on purpose: degrees * pi / 180.0 rounds differently.
constexpr double radians(double degrees) noexcept { return degrees * (std::numbers::pi / 180.0); }

// Converts an angle from radians to degrees.
// In: radians, in radians (any value; not normalized to a full turn).
// Out: radians * (180.0 / pi). Inf maps to Inf, NaN to NaN, -0.0 to -0.0.
// The inverse of radians() to within rounding, not bit for bit: 180.0/pi is not the exact
// reciprocal of pi/180.0.
constexpr double degrees(double radians) noexcept { return radians * (180.0 / std::numbers::pi); }

// x squared, as the single multiply x * x.
// In: x, any value. Out: x * x, so the sign of -0.0 is lost (square(-0.0) is +0.0) and
// square(Inf) is Inf. Never uses pow(), which would round differently.
constexpr double square(double x) noexcept { return x * x; }

// Restricts x to the closed interval [lo, hi].
// In: x, the value to restrict; lo and hi, the bounds, with lo <= hi required. If lo > hi the
// result is meaningless: lo for x < lo, hi for x >= lo (when hi < x), so clamp(5.0, 3.0, 1.0)
// returns 1.0, never what the caller wants.
// Out: x < lo ? lo : (hi < x ? hi : x), exactly. A value equal to a bound is returned unchanged
// (x itself, not the bound).
// Edge cases: NaN x returns NaN rather than lo, keeping an unknown value visible; +/-Inf are
// clamped to the corresponding bound.
constexpr double clamp(double x, double lo, double hi) noexcept {
  return x < lo ? lo : (hi < x ? hi : x);
}

// Linear interpolation between a (t = 0) and b (t = 1).
// In: a and b, the endpoints; t, the parameter, in any range — t outside [0, 1] extrapolates and
// is deliberately not clamped, so callers can project past an edge.
// Out: a + t * (b - a), exactly (the multiply is not contracted with the add).
// lerp(a, b, 0.0) returns a and lerp(a, b, 1.0) returns b bit for bit. Any NaN input gives NaN.
constexpr double lerp(double a, double b, double t) noexcept { return a + t * (b - a); }

// The sign of x, treating anything within a tolerance of zero as zero.
// In: x, the value; tol >= 0, the width of the dead zone, in the unit of x.
// Out: +1 if x > tol, -1 if x < -tol, 0 otherwise, so |x| <= tol gives 0 and the boundary itself
// belongs to the dead zone. Use it where a raw sign() would split on rounding noise:
// sign(crossproduct(u, v), 1e-12) to decide whether two directions are parallel.
// Edge cases: NaN gives 0 (an unknown value is not a direction), +/-Inf give +/-1, and -0.0 gives
// 0. tol < 0 makes the dead zone empty: x == 0 then returns 0 only because -0.0 < 0.0 is false.
constexpr int sign(double x, double tol) noexcept {
  if (x > tol) {
    return 1;
  }
  if (x < -tol) {
    return -1;
  }
  return 0;
}

// Whether a and b are within tol of each other: |a - b| <= tol, inclusive of the boundary.
// In: a and b, the values to compare; tol >= 0, the largest acceptable distance, in the unit of
// the values (0.0 demands a bit-identical difference).
// Out: std::fabs(a - b) <= tol.
// Edge cases: false if a - b is NaN, so NaN never equals anything, not even NaN, and Inf never
// equals Inf. The difference is taken in double, so the test is absolute, not relative; callers
// comparing quantities of very different magnitude must scale tol themselves.
// Marked inline rather than constexpr because std::fabs is not usable in a constant expression.
inline bool approx_equal(double a, double b, double tol) noexcept {
  return std::fabs(a - b) <= tol;
}

// Whether x is within tol of zero: |x| <= tol, inclusive of the boundary.
// In: x, the value; tol >= 0, the largest acceptable magnitude, in the unit of x.
// Out: std::fabs(x) <= tol; false for NaN. Equivalent to approx_equal(x, 0.0, tol), and the
// spelling callers reach for when testing a residual, a determinant, or whether a direction is
// degenerate. Marked inline rather than constexpr because std::fabs is not usable in a constant
// expression.
inline bool approx_zero(double x, double tol) noexcept { return std::fabs(x) <= tol; }

}  // namespace cad::math
