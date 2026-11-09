// vec3.hpp — Vec3: a displacement or direction in 3D space, plus its fixed arithmetic formulas.
//
// A Vec3 is not a location: it is the difference between two Point3 values (see
// "cad/math/point3.hpp"), an offset, a normal or a scale. Keeping the two as separate types lets
// the compiler reject meaningless operations such as adding two locations (SPEC.md §8).
//
// Every formula here is written exactly as fixed by the task so floating-point results are
// reproducible bit for bit across compilers and optimization levels (docs/decisions/D-004): the
// build forbids FMA contraction and fast-math, dot sums strictly left to right, and Vec3/double
// divides each component instead of multiplying by the reciprocal.
#pragma once

#include <cmath>
#include <optional>

namespace cad::math {

// A displacement or direction. The struct holds nothing but the three coordinates, so arrays of it
// can be handed to SIMD code or a C API as-is.
struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// Componentwise sum a + b.
inline constexpr Vec3 operator+(Vec3 a, Vec3 b) noexcept { return {a.x + b.x, a.y + b.y, a.z + b.z}; }

// Componentwise difference a - b.
inline constexpr Vec3 operator-(Vec3 a, Vec3 b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

// The negation of v: every component flipped in sign.
inline constexpr Vec3 operator-(Vec3 v) noexcept { return {-v.x, -v.y, -v.z}; }

// v scaled componentwise by s.
inline constexpr Vec3 operator*(Vec3 v, double s) noexcept { return {v.x * s, v.y * s, v.z * s}; }

// Scalar-times-vector; identical to v * s.
inline constexpr Vec3 operator*(double s, Vec3 v) noexcept { return v * s; }

// v divided componentwise by s. Each component is divided, never multiplied by 1/s, so the result
// is the fixed one (D-004). Division by zero follows IEEE rules: +/-infinity, or NaN for 0/0.
inline constexpr Vec3 operator/(Vec3 v, double s) noexcept { return {v.x / s, v.y / s, v.z / s}; }

// a += b, i.e. a = a + b. Returns a so the assignment can be chained.
inline constexpr Vec3& operator+=(Vec3& a, Vec3 b) noexcept {
  a = a + b;
  return a;
}

// a -= b, i.e. a = a - b. Returns a.
inline constexpr Vec3& operator-=(Vec3& a, Vec3 b) noexcept {
  a = a - b;
  return a;
}

// a *= s, i.e. a = a * s. Returns a.
inline constexpr Vec3& operator*=(Vec3& a, double s) noexcept {
  a = a * s;
  return a;
}

// a /= s, i.e. a = a / s, componentwise. Returns a.
inline constexpr Vec3& operator/=(Vec3& a, double s) noexcept {
  a = a / s;
  return a;
}

// The dot product, evaluated as (a.x*b.x + a.y*b.y) + a.z*b.z in exactly that left-to-right order.
// Rounding differs with any other order, so it is fixed here (D-004).
inline constexpr double dot(Vec3 a, Vec3 b) noexcept {
  return (a.x * b.x + a.y * b.y) + a.z * b.z;
}

// The cross product a x b in a right-handed frame, by the fixed component formula. Swapping the
// arguments negates the result exactly.
inline constexpr Vec3 cross(Vec3 a, Vec3 b) noexcept {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// The squared length of v, i.e. dot(v, v). Exact for the 3-4-12 vector: 169.
inline constexpr double length_squared(Vec3 v) noexcept { return dot(v, v); }

// The length of v, i.e. sqrt(length_squared(v)). Not constexpr: std::sqrt is not constexpr.
inline double length(Vec3 v) noexcept { return std::sqrt(length_squared(v)); }

// The unit vector in the direction of v, v / length(v), one sqrt followed by one division per
// component. Returns std::nullopt when length(v) <= min_length (inclusive: a vector of exactly
// min_length is rejected) or when length(v) is not finite, which happens when any component of v
// is infinite or NaN.
inline std::optional<Vec3> normalized(Vec3 v, double min_length) noexcept {
  const double len = length(v);
  if (!std::isfinite(len) || len <= min_length) return std::nullopt;
  return v / len;
}

// True when the distance length(a - b) is at most tol; the tolerance is inclusive. This is the
// distance, not a per-component bound. False when any coordinate of a or b is NaN, because every
// IEEE comparison with NaN is false.
inline bool approx_equal(Vec3 a, Vec3 b, double tol) noexcept { return length(a - b) <= tol; }

}  // namespace cad::math
