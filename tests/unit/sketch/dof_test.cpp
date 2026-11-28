// dof_test.cpp — acceptance tests for T-370: the degrees of freedom of a sketch as the free columns
// of its matrix of derivatives (cad/sketch/dof.hpp: free_columns; SPEC §4.2.3,
// docs/algorithms/sketch.md "Degrees of freedom").
//
// - no rows: every column is free; a full-rank square matrix: none is;
// - the columns are tried in order, so of the coordinates that could be called free the later ones are;
// - elimination: a column that depends on earlier pivot columns is free, and a repeated row adds
//   nothing; the pivot row is searched among all rows not used yet;
// - the pivot test is strictly greater than min_pivot;
// - the rectangle of the design note: fully constrained, and with one constraint less exactly d.u;
// - bad input is refused with the list left as it was.
#include "cad/sketch/dof.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <limits>
#include <vector>

namespace s = cad::sketch;

namespace {

using Cols = std::vector<std::size_t>;

// The free columns of the m x n matrix j, or {999} when the call is refused. The list starts with
// old contents, which a success must replace.
Cols free_of(const std::vector<double>& j, std::size_t m, std::size_t n, double min_pivot = 1e-9) {
  Cols f = {7, 7, 7};
  if (!s::free_columns(j, m, n, min_pivot, f)) return {999};
  return f;
}

// Row of n zeros with the given (column, value) entries.
std::vector<double> row(std::size_t n, const std::vector<std::pair<std::size_t, double>>& e) {
  std::vector<double> r(n, 0.0);
  for (const auto& kv : e) r[kv.first] = kv.second;
  return r;
}

std::vector<double> stack(const std::vector<std::vector<double>>& rows) {
  std::vector<double> j;
  for (const auto& r : rows) j.insert(j.end(), r.begin(), r.end());
  return j;
}

// The matrix of the design note's rectangle at its solution (0,0) (40,0) (40,30) (0,30); columns
// a.u a.v b.u b.v c.u c.v d.u d.v.
std::vector<std::vector<double>> rectangle_rows() {
  return {row(8, {{0, 1.0}}),             // fix a: u
          row(8, {{1, 1.0}}),             // fix a: v
          row(8, {{1, -1.0}, {3, 1.0}}),  // horizontal a b
          row(8, {{2, -1.0}, {4, 1.0}}),  // vertical b c
          row(8, {{5, -1.0}, {7, 1.0}}),  // horizontal c d
          row(8, {{0, -1.0}, {2, 1.0}}),  // distance a b 40: dx / d = 1
          row(8, {{3, -1.0}, {5, 1.0}}),  // distance b c 30: dy / d = 1
          row(8, {{6, -1.0}, {0, 1.0}})}; // vertical d a
}

}  // namespace

CAD_TEST(no_rows_and_full_rank) {
  CAD_CHECK(free_of({}, 0, 4) == Cols({0, 1, 2, 3}));
  CAD_CHECK(free_of({}, 0, 0) == Cols({}));
  CAD_CHECK(free_of({}, 3, 0) == Cols({}));
  CAD_CHECK(free_of({1.0, 0.0, 0.0, 1.0}, 2, 2) == Cols({}));
  CAD_CHECK(free_of({2.0, 1.0, 1.0, 3.0}, 2, 2) == Cols({}));
  // A fixed point among three: its two columns are pivots, the other four are free.
  CAD_CHECK(free_of(stack({row(6, {{2, 1.0}}), row(6, {{3, 1.0}})}), 2, 6) == Cols({0, 1, 4, 5}));
}

CAD_TEST(columns_in_order) {
  // A lone distance between a and b on a slope: one row, four columns. The first column is the pivot,
  // so a.u is the constrained coordinate and a.v, b.u, b.v are listed.
  CAD_CHECK(free_of({-0.6, -0.8, 0.6, 0.8}, 1, 4) == Cols({1, 2, 3}));
  // The same with the segment vertical: the row is (0, -1, 0, 1), so a.u is free and a.v is the pivot.
  CAD_CHECK(free_of({0.0, -1.0, 0.0, 1.0}, 1, 4) == Cols({0, 2, 3}));
  // One row whose only entry is in the last column: the row is still unused when that column comes.
  CAD_CHECK(free_of({0.0, 0.0, 5.0}, 1, 3) == Cols({0, 1}));
  // More rows than columns: at most n pivots.
  CAD_CHECK(free_of({1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, 3, 2) == Cols({}));
  CAD_CHECK(free_of({1.0, 2.0, 2.0, 4.0, 3.0, 6.0}, 3, 2) == Cols({1}));
}

CAD_TEST(elimination) {
  // Rows (1, 1, 0) and (1, 1, 1): after column 0 the second row is (0, 0, 1), so column 1 depends on
  // column 0 and is free, and column 2 is a pivot.
  CAD_CHECK(free_of({1.0, 1.0, 0.0, 1.0, 1.0, 1.0}, 2, 3) == Cols({1}));
  // A repeated row adds nothing.
  CAD_CHECK(free_of({1.0, 2.0, 1.0, 2.0}, 2, 2) == Cols({1}));
  CAD_CHECK(free_of({3.0, -6.0, 9.0, -1.0, 2.0, -3.0, 2.0, -4.0, 6.0}, 3, 3) == Cols({1, 2}));
  // The third row is the sum of the first two.
  CAD_CHECK(free_of({1.0, 0.0, 2.0, 0.0, 1.0, 3.0, 1.0, 1.0, 5.0}, 3, 3) == Cols({2}));
  // ... and is not when its last entry differs.
  CAD_CHECK(free_of({1.0, 0.0, 2.0, 0.0, 1.0, 3.0, 1.0, 1.0, 6.0}, 3, 3) == Cols({}));
  // The pivot of a column is searched in every unused row: a zero on top is not the end.
  CAD_CHECK(free_of({0.0, 1.0, 1.0, 0.0}, 2, 2) == Cols({}));
  CAD_CHECK(free_of({0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0}, 3, 3) == Cols({}));
  // A used row is not used again: one row cannot be the pivot of two columns.
  CAD_CHECK(free_of({1.0, 1.0, 0.0, 0.0}, 2, 2) == Cols({1}));
  // After a free column the pivot row is still the first unused one, and every row below IT is
  // reduced: rows (0, 1, 1) twice. Column 0 is free, column 1 is a pivot, column 2 depends on it.
  CAD_CHECK(free_of({0.0, 1.0, 1.0, 0.0, 1.0, 1.0}, 2, 3) == Cols({0, 2}));
  CAD_CHECK(free_of({0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 4.0, 3.0}, 3, 4) == Cols({0, 1}));
  // The multiplier is entry / pivot: rows (2, 4, 1), (1, 2, 1). Column 1 is free, column 2 is not.
  CAD_CHECK(free_of({2.0, 4.0, 1.0, 1.0, 2.0, 1.0}, 2, 3) == Cols({1}));
  // After a swap the whole rest of the row moves: rows (0, 1, 2), (1, 0, 0), (1, 1, 2). Column 0's pivot
  // is row 1; then (0, 1, 2) and (0, 1, 2) remain, so column 2 is free.
  CAD_CHECK(free_of({0.0, 1.0, 2.0, 1.0, 0.0, 0.0, 1.0, 1.0, 2.0}, 3, 3) == Cols({2}));
}

CAD_TEST(pivot_tolerance) {
  // Strictly greater than min_pivot.
  CAD_CHECK(free_of({1e-9, 1.0}, 1, 2, 1e-6) == Cols({0}));
  CAD_CHECK(free_of({1e-9, 1.0}, 1, 2, 0.0) == Cols({1}));
  CAD_CHECK(free_of({0.5, 0.0}, 1, 2, 0.5) == Cols({0, 1}));
  CAD_CHECK(free_of({-0.5, 0.0}, 1, 2, 0.25) == Cols({1}));
  CAD_CHECK(free_of({0.0, 0.0}, 1, 2, 0.0) == Cols({0, 1}));
  // The largest entry of the column decides, wherever it is: (1e-8, 1) over (1, 1).
  CAD_CHECK(free_of({1e-8, 1.0, 1.0, 1.0}, 2, 2, 1e-6) == Cols({}));
  // Magnitude, not value: -3 is a larger pivot than 1.
  CAD_CHECK(free_of({1.0, 0.0, -3.0, 0.0}, 2, 2, 2.0) == Cols({1}));
  // What elimination leaves is judged by the same tolerance: (1, 1), (1, 1 + 1e-7).
  CAD_CHECK(free_of({1.0, 1.0, 1.0, 1.0 + 1e-7}, 2, 2, 1e-6) == Cols({1}));
  CAD_CHECK(free_of({1.0, 1.0, 1.0, 1.0 + 1e-7}, 2, 2, 1e-9) == Cols({}));
}

CAD_TEST(rectangle) {
  std::vector<std::vector<double>> rows = rectangle_rows();
  CAD_CHECK(free_of(stack(rows), 8, 8) == Cols({}));
  // Without `vertical d a`, d may slide sideways: d.u, column 6.
  rows.pop_back();
  CAD_CHECK(free_of(stack(rows), 7, 8) == Cols({6}));
  // Also without `fix a`: the whole sketch may move as well. Five constraints leave three of the
  // eight coordinates free; columns are tried in order, so the early ones (a.u, a.v, b.u, b.v) become
  // pivots and the list names c.u, d.u and d.v.
  rows.erase(rows.begin(), rows.begin() + 2);
  CAD_CHECK(free_of(stack(rows), 5, 8) == Cols({4, 6, 7}));
}

CAD_TEST(bad_input) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Cols refused = {999};
  // The matrix must have exactly m * n entries.
  CAD_CHECK(free_of({1.0, 2.0, 3.0}, 2, 2) == refused);
  CAD_CHECK(free_of({1.0, 2.0, 3.0, 4.0, 5.0}, 2, 2) == refused);
  CAD_CHECK(free_of({1.0}, 0, 4) == refused);
  CAD_CHECK(free_of({}, 1, 1) == refused);
  // min_pivot must be finite and not negative.
  for (const double t : {-1e-12, inf, -inf, nan}) CAD_CHECK(free_of({1.0, 0.0, 0.0, 1.0}, 2, 2, t) == refused);
  // Every entry must be finite.
  for (const double bad : {inf, -inf, nan})
    for (const std::size_t at : {0u, 1u, 3u}) {
      std::vector<double> j = {1.0, 0.0, 0.0, 1.0};
      j[at] = bad;
      CAD_CHECK(free_of(j, 2, 2) == refused);
    }
  // A refused call leaves the list as it was.
  Cols f = {4, 2};
  CAD_CHECK(!s::free_columns(std::vector<double>({1.0, nan}), 1, 2, 1e-9, f) && f == Cols({4, 2}));
  // The matrix is not changed (it is taken as const; this is the same call twice).
  const std::vector<double> j = {0.0, 1.0, 2.0, 1.0, 0.0, 0.0, 1.0, 1.0, 2.0};
  CAD_CHECK(free_of(j, 3, 3) == free_of(j, 3, 3));
}
