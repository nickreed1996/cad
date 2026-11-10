// dense.hpp — solves a small dense linear system A x = b by Gaussian elimination with partial
// pivoting (SPEC §13, "small dense linear algebra").
//
// Who uses it: the sketch constraint solver (one Newton step per iteration, a few dozen unknowns)
// and surface-surface intersection (the Jacobian of a 2x2 to 4x4 system). Matrices here are small,
// so the plain O(n^3) elimination below is the right tool; sparse solvers would only be worth it
// once a profile asks for them.
//
// Method. Forward elimination turns A into an upper-triangular factor, then back substitution
// reads x off the last row upwards. Partial pivoting picks, as the pivot for column k, the row of
// greatest |a(row, k)| among rows k .. n - 1 and swaps it into place. That keeps every multiplier
// f = a(i, k) / a(k, k) at |f| <= 1, so elimination cannot amplify rounding by multiplying by a
// large factor, and it lets a zero leading entry be solved at all.
//
// Reproducibility (docs/decisions/D-004). The result is bit-identical for a given input because
// three things are fixed here and must not be changed casually:
//   * the pivot rule: strictly greater magnitude, scanned from the top down, so on a tie the row
//     already held (the lower index) is kept;
//   * the order of the arithmetic: the loops and the expressions in solve_linear are the formula.
//     Do not "simplify" one, reassociate a sum, or hoist a common subexpression: low bits move;
//   * no contraction: the build passes -ffp-contract=off, so a(i, j) - f * a(k, j) is a rounded
//     multiply and then a rounded subtract on every platform.
//
// Tolerances (AGENTS.md rule 4). min_pivot is the caller's, never a hidden constant. A pivot whose
// magnitude is not strictly greater than min_pivot ends the solve with false; the matrix is
// singular, or too close to singular for the tolerance this caller chose. What "too close" means
// depends on the scale of A, so only the caller can set it. No error bound or condition-number
// claim is made here: none is proven.
//
// In place. a and b are overwritten: on success b holds x, and a holds the factors, but the
// contents of a afterwards are unspecified and callers must not read them. On failure both are
// left in whatever state the elimination reached. Entries of a outside the first n * n, and of b
// outside the first n, are never touched. Every function is inline and noexcept, reads and writes
// only its arguments, so it is thread-safe and usable from parallel solvers.
#pragma once

#include <cmath>
#include <cstddef>
#include <span>
#include <utility>

namespace cad::math {

// Solves A x = b for an n x n matrix A, in place, by Gaussian elimination with partial pivoting.
//
// In: a, A row-major and contiguous, a(i, j) = a[i * n + j], at least n * n entries; overwritten
//     with the elimination's intermediates (contents afterwards unspecified).
//     b, the right-hand side, at least n entries; on success overwritten with the solution x.
//     n, the dimension; n == 0 succeeds and touches nothing.
//     min_pivot >= 0, the smallest pivot magnitude the caller accepts. A tolerance of 0.0 accepts
//     any non-zero pivot; a caller with a model scale passes a tolerance appropriate to it.
// Out: true on success, with x in b[0 .. n - 1]. false if a.size() < n * n, b.size() < n, or a
//     pivot fails the test std::fabs(pivot) > min_pivot; then a and b are unspecified. The test is
//     written so a NaN pivot fails it, and Inf never counts as large: only magnitude compared with
//     a finite tolerance decides.
// Cost: O(n^3) arithmetic, O(1) storage beyond a and b. Thread-safe: touches only its arguments.
inline bool solve_linear(std::span<double> a, std::span<double> b, std::size_t n,
                         double min_pivot) noexcept {
  if (a.size() < n * n || b.size() < n) {
    return false;
  }

  // Forward elimination with partial pivoting.
  for (std::size_t k = 0; k < n; ++k) {
    std::size_t p = k;
    for (std::size_t i = k + 1; i < n; ++i) {
      if (std::fabs(a[i * n + k]) > std::fabs(a[p * n + k])) {
        p = i;
      }
    }
    if (!(std::fabs(a[p * n + k]) > min_pivot)) {
      return false;
    }
    if (p != k) {
      // Columns before k in these rows are no longer read, so from k is enough.
      for (std::size_t j = k; j < n; ++j) {
        std::swap(a[p * n + j], a[k * n + j]);
      }
      std::swap(b[p], b[k]);
    }
    for (std::size_t i = k + 1; i < n; ++i) {
      const double f = a[i * n + k] / a[k * n + k];
      for (std::size_t j = k + 1; j < n; ++j) {
        a[i * n + j] = a[i * n + j] - f * a[k * n + j];
      }
      b[i] = b[i] - f * b[k];
    }
  }

  // Back substitution: b becomes x, last unknown first. Every pivot passed the test above, so no
  // division here is by a value of magnitude <= min_pivot.
  for (std::size_t i = n; i-- > 0;) {
    double s = b[i];
    for (std::size_t j = i + 1; j < n; ++j) {
      s = s - a[i * n + j] * b[j];
    }
    b[i] = s / a[i * n + i];
  }

  return true;
}

}  // namespace cad::math
