// point2.hpp — Point2: a location in a sketch plane, and the affine operations on it.
//
// SPEC.md §4.2: sketch geometry lives in its own 2D plane. A Point2 is a place; a Vec2
// ("cad/math/vec2.hpp") is a displacement. The two are separate types with no implicit conversion, so
// the meaningless combinations never compile: a point plus a point, a point times a scalar, a point
// minus a vector used as a point. What is meaningful is the affine pair — the difference of two points
// is a vector, a point plus a vector is a point — plus distances between points. Same design as
// T-001's Vec3/Point3.
//
// Key rules:
//   - Plain, trivially copyable, standard-layout struct of two doubles, no padding (D-002), in the
//     sketch plane's length units.
//   - Fixed formulas in a fixed order (D-004 rule 4); the build passes -ffp-contract=off, so results
//     are bit-identical for the same input and build.
//   - No operator== and no global epsilon: point comparisons take an explicit tolerance in
//     approx_equal() (AGENTS.md rule 4).
//
// A point stores coordinates, not a frame: it is meaningful only inside the sketch plane that defines
// its origin and axes. Transforms between sketch coordinates and model coordinates come later
// (cad/geom). Thread safety: all functions are pure.
#pragma once

#include "cad/math/vec2.hpp"

namespace cad::math {

// A location in the sketch plane, in that plane's coordinates. Defaulted to the plane's origin.
struct Point2 {
  double x = 0.0;
  double y = 0.0;
};

// The displacement from b to a: {a.x - b.x, a.y - b.y}. A Vec2, deliberately — not a location. This
// is the only subtraction that takes two points, and there is no matching addition of two points.
constexpr Vec2 operator-(Point2 a, Point2 b) noexcept { return {a.x - b.x, a.y - b.y}; }

// Translated point p + v: {p.x + v.x, p.y + v.y}. There is no Point2 + Point2.
constexpr Point2 operator+(Point2 p, Vec2 v) noexcept { return {p.x + v.x, p.y + v.y}; }

// Translated point p - v, i.e. p + (-v).
constexpr Point2 operator-(Point2 p, Vec2 v) noexcept { return {p.x - v.x, p.y - v.y}; }

// Translates p by v in place and returns p. Same arithmetic as p + v.
constexpr Point2& operator+=(Point2& p, Vec2 v) noexcept {
  p = p + v;
  return p;
}

// Translates p by -v in place and returns p. Same arithmetic as p - v.
constexpr Point2& operator-=(Point2& p, Vec2 v) noexcept {
  p = p - v;
  return p;
}

// Squared distance between two points: length_squared(a - b). Prefer it over distance() when only a
// comparison matters; constexpr and sqrt-free, which is what makes containment tests cheap.
constexpr double distance_squared(Point2 a, Point2 b) noexcept { return length_squared(a - b); }

// Euclidean distance length(a - b), in the sketch plane's length units. Not constexpr (sqrt). Can
// overflow to infinity for coordinates above ~1e154; distance_squared() is where to check.
inline double distance(Point2 a, Point2 b) noexcept { return length(a - b); }

// True when the two points are no further apart than tol: distance(a, b) <= tol, tol a distance in the
// sketch plane's units. Inclusive, so tol == 0.0 asks for identical coordinates. False if any input is
// NaN. This is the comparison to use for coincident sketch points and tolerance checks.
inline bool approx_equal(Point2 a, Point2 b, double tol) noexcept { return distance(a, b) <= tol; }

}  // namespace cad::math
