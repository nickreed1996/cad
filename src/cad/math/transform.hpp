// transform.hpp — Transform: a linear map plus a translation, the type that places parts and moves
// geometry (SPEC.md §8).
//
// A Transform holds a Mat3 (the "linear" part: rotation, scale, shear) and a Vec3 (the
// "translation"). Applying it to a point p gives linear * p + translation; applying it to a vector —
// a displacement, a direction, a normal — gives linear * v, because a displacement is not moved by
// a translation. That difference is why points and vectors have separate apply() overloads.
//
// compose(a, b) means "a after b": the result applies b first, then a, matching matrix multiplication
// order. inverse(t) undoes t; it fails when the linear part is too singular, reported as
// std::nullopt, and nothing throws.
//
// Key rules:
//   - Every formula is written exactly once, in the fixed evaluation order the task gives (D-004):
//     apply, compose and inverse are checked with exact comparisons in the acceptance tests, so do
//     not "optimise" one into an algebraically equal form — it would round differently.
//   - rotation() calls the platform's std::sin and std::cos, which are not constexpr. Its results are
//     reproducible bit for bit on one platform and build, and may differ by an ulp between platforms
//     (D-004, "Across platforms"). apply (both overloads), translation and compose are constexpr;
//     rotation, inverse and approx_equal are inline but not constexpr.
//   - Plain, trivially copyable, standard-layout struct of twelve doubles with nothing else stored
//     (D-002), so an array of them can go to SIMD code or across the C API unchanged.
//   - No hidden epsilon and no operator== (AGENTS.md rule 4): approx_equal() takes its tolerance.
//     Exact equality stays meaningful for +0.0, the identity, or a value the caller built with the
//     same formula.
//
// Builds on "cad/math/mat3.hpp", "cad/math/vec3.hpp" and "cad/math/point3.hpp" and adds no
// dependencies of its own. Thread safety: every function is pure.
#pragma once

#include <cmath>
#include <optional>

#include "cad/math/mat3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::math {

// A linear map followed by a translation: p' = linear * p + translation. The default is the identity,
// which maps every point and vector to itself exactly.
struct Transform {
  Mat3 linear = Mat3::identity();
  Vec3 translation{};
};

// t applied to the point p: the component k of the result is (t.linear * Vec3{p.x, p.y, p.z}).k +
// t.translation.k. The linear product is cad::math::operator*(const Mat3&, Vec3), so each of its
// components is the fixed left-to-right dot product (D-004). Non-finite entries propagate under
// IEEE rules.
constexpr Point3 apply(const Transform& t, Point3 p) noexcept {
  const Vec3 v = t.linear * Vec3{p.x, p.y, p.z};
  const Vec3 w = v + t.translation;
  return Point3{w.x, w.y, w.z};
}

// t applied to the vector v: t.linear * v. A vector is a displacement, so t.translation does not
// apply to it; only the linear part is used.
constexpr Vec3 apply(const Transform& t, Vec3 v) noexcept { return t.linear * v; }

// The pure translation by v: identity linear part and translation v, so apply() adds v to a point and
// leaves a vector unchanged.
constexpr Transform translation(Vec3 v) noexcept { return Transform{Mat3::identity(), v}; }

// Rotation by `angle` radians about the unit vector `axis`, right-hand rule (a positive angle turns
// +x towards +y about +z), with no translation. `axis` must already have unit length; the caller
// guarantees it, and with a non-unit axis the result is not a rotation.
//
// With c = std::cos(angle), s = std::sin(angle), t = 1.0 - c and (x, y, z) = axis, the nine entries
// are Rodrigues' formula written in the fixed order below (D-004). `angle` is in radians and may be
// any finite value; the entries of the result are finite for finite input, and are NaN if `axis` or
// `angle` is NaN. Not constexpr: std::cos is not constexpr.
inline Transform rotation(Vec3 axis, double angle) noexcept {
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  const double t = 1.0 - c;
  const double x = axis.x;
  const double y = axis.y;
  const double z = axis.z;
  Transform r{};
  r.linear.m[0][0] = t * x * x + c;
  r.linear.m[0][1] = t * x * y - s * z;
  r.linear.m[0][2] = t * x * z + s * y;
  r.linear.m[1][0] = t * x * y + s * z;
  r.linear.m[1][1] = t * y * y + c;
  r.linear.m[1][2] = t * y * z - s * x;
  r.linear.m[2][0] = t * x * z - s * y;
  r.linear.m[2][1] = t * y * z + s * x;
  r.linear.m[2][2] = t * z * z + c;
  return r;
}

// a after b: apply(compose(a, b), p) equals apply(a, apply(b, p)) up to rounding. Exactly
// linear = a.linear * b.linear and translation = a.linear * b.translation + a.translation, using the
// fixed products and sums of cad::math::operator*(const Mat3&, const Mat3&) and the Vec3 operators.
// Order matters: compose(a, b) and compose(b, a) differ in general.
constexpr Transform compose(const Transform& a, const Transform& b) noexcept {
  return Transform{a.linear * b.linear, a.linear * b.translation + a.translation};
}

// The transform that undoes t: linear = inverse(t.linear, min_abs_det) and
// translation = -(linear * t.translation), so compose(result, t) is the identity up to rounding.
// min_abs_det is the caller's singularity threshold for the determinant and is passed straight to
// inverse(const Mat3&, double). Returns std::nullopt when that inverse fails — a non-finite
// determinant or |determinant| <= min_abs_det — and a rotation-only t always succeeds for a small
// threshold, since its determinant is 1 up to rounding.
//
// Not constexpr: inverse(const Mat3&, double) needs std::isfinite and std::fabs at runtime.
inline std::optional<Transform> inverse(const Transform& t, double min_abs_det) noexcept {
  const std::optional<Mat3> li = inverse(t.linear, min_abs_det);
  if (!li) return std::nullopt;
  return Transform{*li, -(*li * t.translation)};
}

// True when the linear parts agree and the translations agree: on the linear part this is the
// per-entry bound of approx_equal(const Mat3&, const Mat3&, double), on the translation the distance
// bound of approx_equal(const Vec3&, const Vec3&, double). Both use the same `tol` and both
// are inclusive. False if any compared value is NaN.
inline bool approx_equal(const Transform& a, const Transform& b, double tol) noexcept {
  return approx_equal(a.linear, b.linear, tol) && approx_equal(a.translation, b.translation, tol);
}

}  // namespace cad::math
