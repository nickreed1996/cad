// constraints_test.cpp — acceptance tests for T-368: the residuals of a sketch's constraints and
// their matrix of partial derivatives (cad/sketch/constraints.hpp: Constraint, residual_count,
// evaluate; SPEC §4.2, docs/algorithms/sketch.md).
//
// - each kind: its residuals at a point, zero when the constraint holds, and its derivatives;
// - the rows follow the constraints in order, two rows for fixed and coincident, one for the others;
//   every entry a constraint does not touch is zero;
// - the derivatives agree with a finite difference of the residuals;
// - what is refused: an odd number of coordinates, a point out of range, the same point twice, a
//   distance that is not positive and finite — with r and jac left as they were.
#include "cad/sketch/constraints.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace s = cad::sketch;
using K = s::ConstraintKind;

namespace {

bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) <= tol; }

s::Constraint con(K kind, std::uint32_t p, std::uint32_t q = 0, double a = 0.0, double b = 0.0) {
  s::Constraint c;
  c.kind = kind;
  c.p = p;
  c.q = q;
  c.a = a;
  c.b = b;
  return c;
}

// Four points: 0 at (1, 2), 1 at (4, 6), 2 at (4, -1), 3 at (-3, 2).
const std::vector<double> kX = {1.0, 2.0, 4.0, 6.0, 4.0, -1.0, -3.0, 2.0};

struct Eval {
  bool ok = false;
  std::vector<double> r;
  std::vector<double> jac;
};

Eval eval(const std::vector<s::Constraint>& cs, const std::vector<double>& x) {
  Eval e;
  e.ok = s::evaluate(cs, x, e.r, e.jac);
  return e;
}

// Row `row` of the matrix has exactly these non-zero entries (column, value) and zeros elsewhere.
bool row_is(const Eval& e, std::size_t row, std::size_t n, const std::vector<std::pair<std::size_t, double>>& want) {
  for (std::size_t j = 0; j < n; ++j) {
    double w = 0.0;
    for (const auto& kv : want)
      if (kv.first == j) w = kv.second;
    if (!near(e.jac[row * n + j], w)) return false;
  }
  return true;
}

}  // namespace

CAD_TEST(each_kind) {
  {  // fixed: point 1 at (4, 6) asked to be at (5, 4)
    const Eval e = eval({con(K::fixed, 1, 0, 5.0, 4.0)}, kX);
    CAD_REQUIRE(e.ok && e.r.size() == 2u && e.jac.size() == 16u);
    CAD_CHECK(near(e.r[0], -1.0) && near(e.r[1], 2.0));
    CAD_CHECK(row_is(e, 0, 8, {{2, 1.0}}) && row_is(e, 1, 8, {{3, 1.0}}));
    const Eval z = eval({con(K::fixed, 1, 0, 4.0, 6.0)}, kX);
    CAD_CHECK(z.ok && z.r[0] == 0.0 && z.r[1] == 0.0);
  }
  {  // coincident: q - p, point 0 (1, 2) and point 3 (-3, 2)
    const Eval e = eval({con(K::coincident, 0, 3)}, kX);
    CAD_REQUIRE(e.ok && e.r.size() == 2u);
    CAD_CHECK(near(e.r[0], -4.0) && near(e.r[1], 0.0));
    CAD_CHECK(row_is(e, 0, 8, {{0, -1.0}, {6, 1.0}}) && row_is(e, 1, 8, {{1, -1.0}, {7, 1.0}}));
  }
  {  // horizontal: the v difference; points 0 and 3 are level, points 0 and 1 are not
    const Eval e = eval({con(K::horizontal, 0, 3), con(K::horizontal, 0, 1)}, kX);
    CAD_REQUIRE(e.ok && e.r.size() == 2u);
    CAD_CHECK(e.r[0] == 0.0 && near(e.r[1], 4.0));
    CAD_CHECK(row_is(e, 0, 8, {{1, -1.0}, {7, 1.0}}) && row_is(e, 1, 8, {{1, -1.0}, {3, 1.0}}));
  }
  {  // vertical: the u difference; points 1 and 2 are one above the other
    const Eval e = eval({con(K::vertical, 1, 2), con(K::vertical, 3, 1)}, kX);
    CAD_REQUIRE(e.ok && e.r.size() == 2u);
    CAD_CHECK(e.r[0] == 0.0 && near(e.r[1], 7.0));
    CAD_CHECK(row_is(e, 0, 8, {{2, -1.0}, {4, 1.0}}) && row_is(e, 1, 8, {{6, -1.0}, {2, 1.0}}));
  }
  {  // distance: points 0 and 1 are 5 apart (3, 4)
    const Eval e = eval({con(K::distance, 0, 1, 5.0)}, kX);
    CAD_REQUIRE(e.ok && e.r.size() == 1u);
    CAD_CHECK(e.r[0] == 0.0);
    CAD_CHECK(row_is(e, 0, 8, {{0, -0.6}, {1, -0.8}, {2, 0.6}, {3, 0.8}}));
    // Asked to be 10 apart: (25 - 100) / 20; asked to be 2.5: (25 - 6.25) / 5.
    const Eval far = eval({con(K::distance, 0, 1, 10.0)}, kX);
    CAD_CHECK(far.ok && near(far.r[0], -3.75) && row_is(far, 0, 8, {{0, -0.3}, {1, -0.4}, {2, 0.3}, {3, 0.4}}));
    const Eval close = eval({con(K::distance, 1, 0, 2.5)}, kX);
    CAD_CHECK(close.ok && near(close.r[0], 3.75) && row_is(close, 0, 8, {{2, 1.2}, {3, 1.6}, {0, -1.2}, {1, -1.6}}));
    // Two points at the same place: the residual is -d / 2 and every derivative is zero, not NaN.
    const Eval same = eval({con(K::distance, 0, 1, 4.0)}, {2.0, 3.0, 2.0, 3.0});
    CAD_CHECK(same.ok && near(same.r[0], -2.0) && row_is(same, 0, 4, {}));
  }
}

CAD_TEST(rows_in_order) {
  const std::vector<s::Constraint> cs = {con(K::distance, 2, 3, 7.0), con(K::fixed, 0, 0, 1.0, 2.0),
                                         con(K::vertical, 1, 2), con(K::coincident, 3, 0),
                                         con(K::horizontal, 0, 3)};
  CAD_CHECK(s::residual_count(cs) == 7u);
  CAD_CHECK(s::residual_count({}) == 0u);
  const Eval e = eval(cs, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 7u && e.jac.size() == 56u);
  // distance 2-3: (49 + 9 - 49) / 14; then fixed (2 rows, both satisfied); vertical 1-2; coincident
  // 3-0 (2 rows); horizontal 0-3.
  CAD_CHECK(near(e.r[0], 9.0 / 14.0) && e.r[1] == 0.0 && e.r[2] == 0.0 && e.r[3] == 0.0 && near(e.r[4], 4.0) &&
            near(e.r[5], 0.0) && e.r[6] == 0.0);
  CAD_CHECK(row_is(e, 0, 8, {{4, 1.0}, {5, -3.0 / 7.0}, {6, -1.0}, {7, 3.0 / 7.0}}));
  CAD_CHECK(row_is(e, 1, 8, {{0, 1.0}}) && row_is(e, 2, 8, {{1, 1.0}}));
  CAD_CHECK(row_is(e, 3, 8, {{2, -1.0}, {4, 1.0}}));
  CAD_CHECK(row_is(e, 4, 8, {{6, -1.0}, {0, 1.0}}) && row_is(e, 5, 8, {{7, -1.0}, {1, 1.0}}));
  CAD_CHECK(row_is(e, 6, 8, {{1, -1.0}, {7, 1.0}}));
  // Whatever r and jac held before is replaced, zeros included: the same call into used vectors.
  Eval again;
  again.r.assign(7, 5.0);
  again.jac.assign(56, 5.0);
  CAD_CHECK(s::evaluate(cs, kX, again.r, again.jac) && again.r == e.r && again.jac == e.jac);
  again.r.assign(100, 5.0);
  again.jac.assign(3, 5.0);
  CAD_CHECK(s::evaluate(cs, kX, again.r, again.jac) && again.r == e.r && again.jac == e.jac);
  // No constraints: empty outputs, also for no points; whatever was in r and jac is replaced.
  Eval none;
  none.r = {1.0, 2.0};
  none.jac = {3.0};
  CAD_CHECK(s::evaluate({}, kX, none.r, none.jac) && none.r.empty() && none.jac.empty());
  CAD_CHECK(s::evaluate({}, {}, none.r, none.jac) && none.r.empty() && none.jac.empty());
}

CAD_TEST(derivatives_match_a_finite_difference) {
  const std::vector<s::Constraint> cs = {con(K::fixed, 2, 0, 0.5, -0.25), con(K::coincident, 0, 2),
                                         con(K::horizontal, 3, 1),        con(K::vertical, 0, 3),
                                         con(K::distance, 0, 1, 3.5),     con(K::distance, 3, 2, 11.0)};
  const std::vector<double> x = {0.3, -1.7, 2.9, 4.1, -5.5, 0.8, 7.25, 3.125};
  const Eval e = eval(cs, x);
  CAD_REQUIRE(e.ok);
  const std::size_t m = e.r.size();
  const std::size_t n = x.size();
  const double h = 1e-6;
  for (std::size_t j = 0; j < n; ++j) {
    std::vector<double> lo = x;
    std::vector<double> hi = x;
    lo[j] -= h;
    hi[j] += h;
    const Eval a = eval(cs, lo);
    const Eval b = eval(cs, hi);
    CAD_REQUIRE(a.ok && b.ok);
    for (std::size_t i = 0; i < m; ++i) {
      CAD_CHECK(near(e.jac[i * n + j], (b.r[i] - a.r[i]) / (2.0 * h), 1e-7));
    }
  }
}

CAD_TEST(what_is_refused) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto refused = [](const std::vector<s::Constraint>& cs, const std::vector<double>& x) {
    std::vector<double> r = {9.0};
    std::vector<double> jac = {8.0, 7.0};
    return !s::evaluate(cs, x, r, jac) && r == std::vector<double>({9.0}) && jac == std::vector<double>({8.0, 7.0});
  };
  // An odd number of coordinates.
  CAD_CHECK(refused({}, {1.0, 2.0, 3.0}));
  CAD_CHECK(refused({con(K::fixed, 0, 0, 1.0, 2.0)}, {1.0}));
  // A point out of range: four points are 0..3.
  CAD_CHECK(refused({con(K::fixed, 4, 0, 1.0, 2.0)}, kX));
  CAD_CHECK(refused({con(K::horizontal, 0, 4)}, kX));
  CAD_CHECK(refused({con(K::distance, 4, 0, 1.0)}, kX));
  CAD_CHECK(refused({con(K::coincident, 0, 1)}, {}));
  // A good constraint first does not save a bad one after it.
  CAD_CHECK(refused({con(K::horizontal, 0, 1), con(K::vertical, 2, 9)}, kX));
  // The same point twice.
  for (const K k : {K::coincident, K::horizontal, K::vertical}) CAD_CHECK(refused({con(k, 2, 2)}, kX));
  CAD_CHECK(refused({con(K::distance, 1, 1, 3.0)}, kX));
  // fixed has one point: its q is not looked at.
  CAD_CHECK(eval({con(K::fixed, 3, 3, 1.0, 2.0)}, kX).ok && eval({con(K::fixed, 3, 99, 1.0, 2.0)}, kX).ok);
  // A distance must be finite and greater than 0; a fixed position must be finite.
  for (const double d : {0.0, -1.0, inf, -inf, nan}) CAD_CHECK(refused({con(K::distance, 0, 1, d)}, kX));
  CAD_CHECK(refused({con(K::fixed, 0, 0, nan, 0.0)}, kX) && refused({con(K::fixed, 0, 0, 0.0, inf)}, kX));
  // The other kinds do not look at a and b.
  CAD_CHECK(eval({con(K::horizontal, 0, 1, nan, inf), con(K::coincident, 0, 1, -1.0, nan)}, kX).ok);
}
