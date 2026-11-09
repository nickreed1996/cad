// mat3.hpp — Mat3: a 3x3 matrix of doubles for rotations and linear maps, plus its fixed formulas.
//
// A Mat3 is a linear map on Vec3 values (rotations, scales, shears); it carries no translation.
// Rigid and framed transforms are later tasks and are built on top of this type (SPEC.md §8).
//
// Key rules:
//   - Row-major storage: m[row][column], so m[1][2] is row 1, column 2. Rows and columns are read
//     with row()/column(); from_rows()/from_columns() build from either view.
//   - Matrices multiply column vectors on the left: (a * v) is the vector whose x, y, z are the
//     dot products of v with the three rows of a. There is no v * a.
//   - Every formula is written exactly once, in a fixed evaluation order (D-004 rule 4): the
//     matrix-matrix product sums its three terms strictly left to right, the determinant is the
//     triple product of the rows, and the inverse divides each component of a cross product by the
//     determinant (never by a precomputed reciprocal). The build adds -ffp-contract=off, so the same
//     input and the same build give bit-identical results whatever the thread count or -O level.
//     Tests check these formulas with CAD_CHECK_EXACT; do not "optimise" one into another form.
//   - Plain, trivially copyable, standard-layout struct of nine doubles with nothing else stored
//     (D-002), so an array of them can go to SIMD code or across the C API unchanged.
//   - No hidden epsilon and no operator== (AGENTS.md rule 4): approx_equal() takes its tolerance.
//     Exact equality stays meaningful for +0.0, identity, or a value the caller built with the same
//     formula. Expected failures (a matrix too singular to invert) come back as std::optional;
//     nothing throws.
//
// All the arithmetic is constexpr except inverse() and approx_equal(), which need std::isfinite and
// std::fabs on a runtime value. Indices are std::size_t and must be < 3; there is no bounds check,
// matching the rest of the kernel's fixed-size value types. Thread safety: every function is pure.
#pragma once

#include <cmath>
#include <cstddef>
#include <optional>

#include "cad/math/vec3.hpp"

namespace cad::math {

// A 3x3 linear map, stored row-major in m[row][column].
// Defaulted to the all-zero matrix, which maps every vector to the zero vector; use identity() for
// the neutral element of multiplication.
struct Mat3 {
  double m[3][3] = {};

  // The identity matrix: 1 on the diagonal, 0 elsewhere. a * identity() and identity() * a both
  // return a exactly.
  static constexpr Mat3 identity() noexcept {
    Mat3 r{};
    r.m[0][0] = 1.0;
    r.m[1][1] = 1.0;
    r.m[2][2] = 1.0;
    return r;
  }

  // The matrix whose rows are r0, r1 and r2, in that order: m[i][j] comes from component j of ri.
  static constexpr Mat3 from_rows(Vec3 r0, Vec3 r1, Vec3 r2) noexcept {
    return Mat3{{{r0.x, r0.y, r0.z}, {r1.x, r1.y, r1.z}, {r2.x, r2.y, r2.z}}};
  }

  // The matrix whose columns are c0, c1 and c2, in that order: m[i][j] comes from component i of cj.
  // Handy when the images of the three basis vectors are what is known — they are the columns.
  static constexpr Mat3 from_columns(Vec3 c0, Vec3 c1, Vec3 c2) noexcept {
    return Mat3{{{c0.x, c1.x, c2.x}, {c0.y, c1.y, c2.y}, {c0.z, c1.z, c2.z}}};
  }
};

// Row i as a vector: {a.m[i][0], a.m[i][1], a.m[i][2]}. Requires i < 3.
constexpr Vec3 row(const Mat3& a, std::size_t i) noexcept { return Vec3{a.m[i][0], a.m[i][1], a.m[i][2]}; }

// Column j as a vector: {a.m[0][j], a.m[1][j], a.m[2][j]}. Requires j < 3.
constexpr Vec3 column(const Mat3& a, std::size_t j) noexcept {
  return Vec3{a.m[0][j], a.m[1][j], a.m[2][j]};
}

// a applied to the column vector v: {dot(row(a,0), v), dot(row(a,1), v), dot(row(a,2), v)}. Each
// dot is cad::math::dot, so each component is summed in its fixed left-to-right order (D-004).
// Components of a or v that are infinite or NaN propagate under IEEE rules.
constexpr Vec3 operator*(const Mat3& a, Vec3 v) noexcept {
  return Vec3{dot(row(a, 0), v), dot(row(a, 1), v), dot(row(a, 2), v)};
}

// The matrix product a * b, i.e. the linear map "apply b first, then a".
// m[i][j] = (a.m[i][0]*b.m[0][j] + a.m[i][1]*b.m[1][j]) + a.m[i][2]*b.m[2][j], summed strictly in
// that order. Any other association rounds differently, so the order is part of the contract
// (D-004). Not commutative: a * b and b * a differ in general.
constexpr Mat3 operator*(const Mat3& a, const Mat3& b) noexcept {
  Mat3 r{};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      r.m[i][j] = (a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j]) + a.m[i][2] * b.m[2][j];
    }
  }
  return r;
}

// The transpose: t.m[i][j] == a.m[j][i], a pure relabelling with no rounding. For a rotation
// matrix this is also the inverse.
constexpr Mat3 transpose(const Mat3& a) noexcept {
  return Mat3::from_rows(Vec3{a.m[0][0], a.m[1][0], a.m[2][0]},
                         Vec3{a.m[0][1], a.m[1][1], a.m[2][1]},
                         Vec3{a.m[0][2], a.m[1][2], a.m[2][2]});
}

// The determinant: dot(row(a,0), cross(row(a,1), row(a,2))), the signed volume of the parallelepiped
// the three rows span. Zero means the rows are linearly dependent, i.e. the map collapses space;
// the sign gives the handedness. Non-finite if any entry is non-finite.
constexpr double determinant(const Mat3& a) noexcept {
  return dot(row(a, 0), cross(row(a, 1), row(a, 2)));
}

// The matrix inverse, by the adjugate formula: with d = determinant(a) and r0, r1, r2 the rows,
// from_columns(cross(r1, r2) / d, cross(r2, r0) / d, cross(r0, r1) / d). Each Vec3 / double divides
// componentwise, so no reciprocal is formed (D-004).
//
// Returns std::nullopt when d is not finite (any entry NaN or infinite) or when |d| <= min_abs_det;
// the threshold is inclusive and is the caller's singularity test — pass 0.0 only when an exact
// zero is the intended cutoff. Near-singular matrices are not detected beyond that bound: the
// result is returned as computed and its accuracy is the caller's responsibility.
inline std::optional<Mat3> inverse(const Mat3& a, double min_abs_det) noexcept {
  const double d = determinant(a);
  if (!std::isfinite(d) || std::fabs(d) <= min_abs_det) return std::nullopt;
  const Vec3 r0 = row(a, 0);
  const Vec3 r1 = row(a, 1);
  const Vec3 r2 = row(a, 2);
  return Mat3::from_columns(cross(r1, r2) / d, cross(r2, r0) / d, cross(r0, r1) / d);
}

// True when every entry satisfies |a.m[i][j] - b.m[i][j]| <= tol; the tolerance is inclusive and is
// a per-entry bound, not a norm of the difference. False as soon as one difference is NaN, because
// every IEEE comparison with NaN is false — the negated test below keeps that behaviour, which a
// "difference > tol" form would lose.
inline bool approx_equal(const Mat3& a, const Mat3& b, double tol) noexcept {
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      if (!(std::fabs(a.m[i][j] - b.m[i][j]) <= tol)) return false;
    }
  }
  return true;
}

}  // namespace cad::math
