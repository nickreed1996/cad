// point3.hpp — Point3: a location in 3D space, plus the affine operations with Vec3.
//
// A Point3 is a location, not a displacement: it becomes a Vec3 only when subtracted from another
// location. The types stay separate so the compiler rejects meaningless operations — there is
// deliberately no Point3 + Point3 and no Point3 * double (SPEC.md §8, docs/architecture.md
// "math").
//
// The formulas are fixed exactly, like those in "cad/math/vec3.hpp", so results are reproducible
// bit for bit (docs/decisions/D-004).
#pragma once

#include "cad/math/vec3.hpp"

namespace cad::math {

// A location. The struct holds nothing but the three coordinates, so arrays of it can be handed to
// SIMD code or a C API as-is.
struct Point3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// The displacement from b to a: q - p is the vector you travel by to get from p to q, so
// p + (q - p) reproduces q component for component.
inline constexpr Vec3 operator-(Point3 a, Point3 b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

// The location reached from p by the displacement v.
inline constexpr Point3 operator+(Point3 p, Vec3 v) noexcept { return {p.x + v.x, p.y + v.y, p.z + v.z}; }

// The location reached from p by the displacement -v.
inline constexpr Point3 operator-(Point3 p, Vec3 v) noexcept { return {p.x - v.x, p.y - v.y, p.z - v.z}; }

// p += v, i.e. p = p + v. Returns p so the assignment can be chained.
inline constexpr Point3& operator+=(Point3& p, Vec3 v) noexcept {
  p = p + v;
  return p;
}

// p -= v, i.e. p = p - v. Returns p.
inline constexpr Point3& operator-=(Point3& p, Vec3 v) noexcept {
  p = p - v;
  return p;
}

// The squared distance between a and b, i.e. length_squared(a - b). Exact for a 3-4-12 offset: 169.
inline constexpr double distance_squared(Point3 a, Point3 b) noexcept { return length_squared(a - b); }

// The distance between a and b, i.e. length(a - b).
inline double distance(Point3 a, Point3 b) noexcept { return length(a - b); }

// True when the distance(a, b) is at most tol; the tolerance is inclusive. False when any
// coordinate of a or b is NaN, because every IEEE comparison with NaN is false.
inline bool approx_equal(Point3 a, Point3 b, double tol) noexcept { return distance(a, b) <= tol; }

}  // namespace cad::math
