// vec2.hpp — Vec2: a 2D vector (a displacement or a direction) inside a sketch plane.
//
// SPEC.md §4.2: sketches are drawn in their own 2D plane, so their geometry needs 2D value types.
// A Vec2 has no location: it says how far apart two things are, or which way something points. A
// location is the separate type Point2 ("cad/math/point2.hpp"); keeping them as two types is what
// makes p1 + p2 or p * 2.0 fail to compile instead of producing plausible wrong geometry (T-001's
// Vec3/Point3 have the same design). Vec2 and Point2 are unrelated types with no implicit
// conversion between them: p - q gives a Vec2, p + v gives a Point2.
//
// Key rules:
//   - Plain, trivially copyable, standard-layout struct of two doubles, no padding (D-002), so an
//     array of them can go to SIMD code or across the C API unchanged.
//   - Every formula below is fixed and written in a fixed evaluation order (D-004 rule 4): the dot
//     product is a.x*b.x + a.y*b.y with no reassociation, scaling divides rather than multiplying by
//     a reciprocal, and the build adds -ffp-contract=off so no fused multiply-add appears. Same
//     input and same build therefore give bit-identical results whatever the thread count. Tests
//     check the formulas with CAD_CHECK_EXACT.
//   - No hidden epsilon and no operator== (D-004, AGENTS.md rule 4): a geometric comparison must
//     state its tolerance, so approx_equal() takes one. Exact equality is still meaningful for +0.0,
//     a zero vector, or a result the caller produced with the same formula.
//   - Expected failures (a vector too short to normalize) come back as std::optional; nothing throws
//     (D-002).
//
// All the arithmetic is constexpr and trivially cheap; only length(), normalized() and approx_equal()
// need a runtime sqrt. Thread safety: all functions are pure and touch no state.
#pragma once

#include <cmath>
#include <optional>

namespace cad::math {

// A displacement or direction in the sketch plane, in the plane's length units.
// Defaulted to the zero vector, which is a valid value (no displacement), not a missing one.
struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

// Componentwise sum: {a.x + b.x, a.y + b.y}. No overflow handling: IEEE semantics.
constexpr Vec2 operator+(Vec2 a, Vec2 b) noexcept { return {a.x + b.x, a.y + b.y}; }

// Componentwise difference a - b, i.e. the displacement that takes b to a.
constexpr Vec2 operator-(Vec2 a, Vec2 b) noexcept { return {a.x - b.x, a.y - b.y}; }

// Reversed vector {-v.x, -v.y}: same length, opposite direction.
constexpr Vec2 operator-(Vec2 v) noexcept { return {-v.x, -v.y}; }

// Scaling: {v.x * s, v.y * s}. s may be negative (reverses the direction) or zero.
constexpr Vec2 operator*(Vec2 v, double s) noexcept { return {v.x * s, v.y * s}; }

// Scaling with the scalar on the left; the same arithmetic as v * s.
constexpr Vec2 operator*(double s, Vec2 v) noexcept { return {v.x * s, v.y * s}; }

// Division by a scalar: {v.x / s, v.y / s}. Dividing rather than multiplying by 1.0 / s is deliberate
// (D-004): it is exact where s is a power of two and keeps results reproducible. s == 0 gives the
// IEEE infinities or NaN, not a failure.
constexpr Vec2 operator/(Vec2 v, double s) noexcept { return {v.x / s, v.y / s}; }

// Adds b to a in place and returns a, so (a += b) *= 2.0 works. Same arithmetic as a + b.
constexpr Vec2& operator+=(Vec2& a, Vec2 b) noexcept {
  a = a + b;
  return a;
}

// Subtracts b from a in place and returns a. Same arithmetic as a - b.
constexpr Vec2& operator-=(Vec2& a, Vec2 b) noexcept {
  a = a - b;
  return a;
}

// Scales a in place and returns a. Same arithmetic as a * s.
constexpr Vec2& operator*=(Vec2& a, double s) noexcept {
  a = a * s;
  return a;
}

// Divides a by s in place and returns a. Same arithmetic as a / s, including s == 0.
constexpr Vec2& operator/=(Vec2& a, double s) noexcept {
  a = a / s;
  return a;
}

// Dot product: a.x*b.x + a.y*b.y. The order is fixed (D-004 rule 4) — do not rewrite it as an FMA or
// in another order; tests compare it bit for bit. Positive when the angle between a and b is acute,
// zero when they are perpendicular (exactly +0.0 for a . perp(a)).
constexpr double dot(Vec2 a, Vec2 b) noexcept { return a.x * b.x + a.y * b.y; }

// 2D cross product: a.x*b.y - a.y*b.x — the z component of the 3D cross product of the two vectors
// lifted into the z = 0 plane. It is the signed area of the parallelogram they span: > 0 when b is
// counter-clockwise from a (counter-clockwise being the positive direction of the sketch plane),
// < 0 when clockwise, 0 when parallel. Fixed order, and cross(b, a) is exactly -cross(a, b).
constexpr double cross(Vec2 a, Vec2 b) noexcept { return a.x * b.y - a.y * b.x; }

// v rotated 90 degrees counter-clockwise: {-v.y, v.x}. Same length as v, exactly perpendicular to it
// (dot(v, perp(v)) is exactly +0.0). perp(v) is the left normal of a curve heading along v.
constexpr Vec2 perp(Vec2 v) noexcept { return {-v.y, v.x}; }

// Squared length: dot(v, v). Prefer it over length() when only a comparison matters (comparing
// distances, testing a bounding box); it stays constexpr and avoids a sqrt.
constexpr double length_squared(Vec2 v) noexcept { return dot(v, v); }

// Euclidean length sqrt(v.x^2 + v.y^2), fixed as std::sqrt(length_squared(v)) (D-004). Not constexpr:
// the standard only makes std::sqrt usable in constant expressions in C++26, and the baseline here is
// C++20 (D-002). Can overflow to infinity for |v| above ~1.3e154 and underflow to zero for tiny
// components; length_squared() is where to check for that. std::hypot would avoid both, but it is not
// reproducible across C libraries (D-004), so it is not used.
inline double length(Vec2 v) noexcept { return std::sqrt(length_squared(v)); }

// Unit vector in the direction of v, or std::nullopt when v is too short to define one.
// min_length is a length (same units as v) and is the caller's tolerance for "no direction": the
// result is nullopt when length(v) <= min_length or length(v) is not finite (NaN or infinity), so
// both degenerate cases are handled by one check and never produce a NaN vector.
// Exactly one sqrt and two divisions: n is v / length(v), so length(n) is a few ulp from 1.0 rather
// than exactly 1.0. nullopt is a normal outcome for a zero-length edge, not an error to report.
inline std::optional<Vec2> normalized(Vec2 v, double min_length) noexcept {
  const double len = length(v);
  if (!std::isfinite(len) || len <= min_length) {
    return std::nullopt;
  }
  return Vec2{v.x / len, v.y / len};
}

// True when the two vectors differ by no more than tol: length(a - b) <= tol, tol a length in the
// sketch plane's units. The bound is inclusive, so tol == 0.0 asks for an exactly equal pair.
// False if any input is NaN, and for an infinite difference unless tol is infinite too.
// There is no relative-tolerance version: sketch tolerances are absolute distances (SPEC §4.2).
inline bool approx_equal(Vec2 a, Vec2 b, double tol) noexcept { return length(a - b) <= tol; }

}  // namespace cad::math
