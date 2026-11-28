// dof.hpp — the degrees of freedom of a sketch, as the free columns of its matrix of derivatives
// (SPEC §4.2.3 "an under-constrained sketch is a warning that lists its degrees of freedom";
// docs/algorithms/sketch.md, section "Degrees of freedom").
//
// Who uses it: nothing yet. The under-constrained warning of SPEC §4.2.3 will ask it which
// coordinates the constraints leave undetermined at the solved position, so it can list them by name
// (`c.u`) and a person can act on one by constraining that coordinate.
//
// Method. Gaussian elimination on a copy of the m x n matrix J of derivatives at the solved
// position, trying the columns in order. For each column the pivot is the row of largest magnitude
// among the rows not used yet; a column whose pivot is not strictly greater than min_pivot gets no
// pivot and is recorded as FREE. Each free column is one degree of freedom. rank counts the pivots
// found so far and is the first unused row; j counts the columns. They differ as soon as a column is
// free, which is why the elimination runs on rows rank .. m - 1 rather than on the diagonal.
//
// Why a free column is a degree of freedom: it is a coordinate that the constraints, given the
// coordinates before it, do not determine. The list depends on the column order, as any such list
// must — with two points joined only by a distance, either point's motion along the line could be
// called free. Taking the columns in file order makes the choice reproducible: the early coordinates
// become pivots, the later ones are listed.
//
// The pivot row is the largest of the unused rows, so every multiplier f = a(i, j) / a(rank, j) has
// |f| <= 1 and elimination does not amplify rounding. Entries of column j below the pivot are not
// written (they would be 0): later steps read only columns after j in those rows. A repeated or
// dependent constraint row reduces to zero and gives no pivot, so redundant constraints do not hide a
// degree of freedom.
//
// Reproducibility (D-004): the loops and expressions in free_columns are the formula — see
// docs/algorithms/sketch.md, section "Degrees of freedom". Do not reassociate or "simplify" one; the
// same input must give the same list on every build. The pivot rule is strictly greater magnitude
// scanned from rank upwards, so on a tie the lower row index is kept.
//
// Tolerances (AGENTS.md rule 4): min_pivot is the caller's, never a hidden constant. The entries of a
// sketch's J are pure numbers of order 1, so it is a pure number; the same test that rejects a small
// pivot judges what elimination leaves of a nearly dependent row.
//
// Cost: O(m n min(m, n)) arithmetic, O(m n) storage for the copy. Thread-safe: reads jac, writes
// only free.
//
// Includes: <cmath> for std::fabs and std::isfinite, <cstddef> for std::size_t, <span> for the
// matrix, <vector> for the copy and the result. No project header is needed.
#pragma once

#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace cad::sketch {

// Finds the free columns of an m x n matrix by elimination that tries the columns in order.
//
// In: jac, the matrix row-major and contiguous, entry (i, j) at jac[i * n + j], exactly m * n
//     entries, every one finite; not changed.
//     m, the number of rows (constraint equations); n, the number of columns (coordinates); either
//     may be 0. With m == 0 every column is free; with n == 0 the list is empty.
//     min_pivot >= 0, the smallest pivot magnitude the caller accepts. A pivot must be strictly
//     greater than it. 0.0 accepts any non-zero pivot.
// Out: true, with free emptied and then filled with the free columns in increasing order. The number
//     of degrees of freedom is free.size(); the rank is n - free.size(). false if jac.size() !=
//     m * n, or min_pivot is not finite or is negative, or an entry of jac is not finite; then free
//     is untouched. The NaN checks are written so a NaN in min_pivot or an entry is refused.
// Cost: O(m n min(m, n)) arithmetic, O(m n) storage for the copy. Thread-safe: writes only free.
inline bool free_columns(std::span<const double> jac, std::size_t m, std::size_t n, double min_pivot,
                         std::vector<std::size_t>& free) {
  if (jac.size() != m * n) {
    return false;
  }
  if (!std::isfinite(min_pivot) || !(min_pivot >= 0.0)) {
    return false;
  }
  for (const double v : jac) {
    if (!std::isfinite(v)) {
      return false;
    }
  }

  std::vector<double> a(jac.begin(), jac.end());
  free.clear();

  std::size_t rank = 0;
  for (std::size_t j = 0; j < n; ++j) {
    if (rank == m) {
      free.push_back(j);
      continue;
    }
    std::size_t p = rank;
    for (std::size_t i = rank + 1; i < m; ++i) {
      if (std::fabs(a[i * n + j]) > std::fabs(a[p * n + j])) {
        p = i;
      }
    }
    if (!(std::fabs(a[p * n + j]) > min_pivot)) {
      free.push_back(j);
      continue;
    }
    if (p != rank) {
      for (std::size_t k = j; k < n; ++k) {
        const double t = a[p * n + k];
        a[p * n + k] = a[rank * n + k];
        a[rank * n + k] = t;
      }
    }
    for (std::size_t i = rank + 1; i < m; ++i) {
      const double f = a[i * n + j] / a[rank * n + j];
      for (std::size_t k = j + 1; k < n; ++k) {
        a[i * n + k] = a[i * n + k] - f * a[rank * n + k];
      }
    }
    rank = rank + 1;
  }
  return true;
}

}  // namespace cad::sketch
