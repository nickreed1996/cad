// line_constraints_test.cpp — acceptance tests for T-383: the residuals and derivatives of the
// line-to-line constraints parallel, perpendicular, equal and angle (cad/sketch/constraints.hpp;
// D-054, docs/algorithms/sketch.md).
//
// - each kind: its residual and its eight derivative entries at a point, exactly; zero when the
//   constraint holds;
// - the angle runs counter-clockwise from the first line to the second, modulo 180 degrees;
// - a point shared by the two lines gets the sum of its two entries;
// - one row per constraint, in order with the older kinds; the derivatives agree with a finite
//   difference;
// - what is refused: a second-line point out of range, a line from a point to itself, the same line
//   twice in either order, L not finite and > 0, an angle's c or s not finite — r and jac untouched.
#include "cad/sketch/constraints.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace s = cad::sketch;
using K = s::ConstraintKind;

namespace {

s::Constraint line2(K kind, std::uint32_t p, std::uint32_t q, std::uint32_t ss, std::uint32_t t, double a,
                    double b = 0.0, double c = 0.0) {
  s::Constraint k;
  k.kind = kind;
  k.p = p;
  k.q = q;
  k.s = ss;
  k.t = t;
  k.a = a;
  k.b = b;
  k.c = c;
  return k;
}

s::Constraint fixed(std::uint32_t p, double a, double b) {
  s::Constraint k;
  k.kind = K::fixed;
  k.p = p;
  k.a = a;
  k.b = b;
  return k;
}

// Four points: 0 at (1, 2), 1 at (4, 6), 2 at (4, -1), 3 at (-3, 2). Line 0->1 is d1 = (3, 4), line
// 2->3 is d2 = (-7, 3).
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

// Row `row` has exactly these entries (column, value), compared exactly, and zeros elsewhere.
bool row_is(const Eval& e, std::size_t row, std::size_t n, const std::vector<std::pair<std::size_t, double>>& want) {
  for (std::size_t j = 0; j < n; ++j) {
    double w = 0.0;
    for (const auto& kv : want)
      if (kv.first == j) w = kv.second;
    if (e.jac[row * n + j] != w) return false;
  }
  return true;
}

// The derivatives of e at x agree with a central difference of the residuals.
bool matches_difference(const std::vector<s::Constraint>& cs, const std::vector<double>& x) {
  const Eval e = eval(cs, x);
  if (!e.ok) return false;
  const std::size_t n = x.size();
  const double h = 1e-6;
  for (std::size_t j = 0; j < n; ++j) {
    std::vector<double> xp = x, xm = x;
    xp[j] += h;
    xm[j] -= h;
    const Eval ep = eval(cs, xp), em = eval(cs, xm);
    for (std::size_t i = 0; i < e.r.size(); ++i) {
      const double fd = (ep.r[i] - em.r[i]) / (2.0 * h);
      if (std::fabs(fd - e.jac[i * n + j]) > 1e-6 * (1.0 + std::fabs(fd))) return false;
    }
  }
  return true;
}

}  // namespace

CAD_TEST(one_row_each) {
  const std::vector<s::Constraint> cs = {line2(K::parallel, 0, 1, 2, 3, 2.0), line2(K::perpendicular, 0, 1, 2, 3, 2.0),
                                         line2(K::equal, 0, 1, 2, 3, 2.0), line2(K::angle, 0, 1, 2, 3, 2.0, 0.5, 0.75)};
  CAD_CHECK(s::residual_count(cs) == 4u);
  const Eval e = eval(cs, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 4u && e.jac.size() == 32u);
  // The new fields default to zero.
  const s::Constraint d{};
  CAD_CHECK(d.s == 0u && d.t == 0u && d.c == 0.0);
}

CAD_TEST(parallel) {
  const Eval e = eval({line2(K::parallel, 0, 1, 2, 3, 2.0)}, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 1u);
  // (3 * 3 - 4 * -7) / 2
  CAD_CHECK_EXACT(e.r[0], 18.5);
  CAD_CHECK(row_is(e, 0, 8, {{0, -1.5}, {1, -3.5}, {2, 1.5}, {3, 3.5}, {4, 2.0}, {5, -1.5}, {6, -2.0}, {7, 1.5}}));
  // Parallel lines, either way round: zero.
  const std::vector<double> x = {0.0, 0.0, 2.0, 1.0, 5.0, 5.0, 9.0, 7.0};
  CAD_CHECK_EXACT(eval({line2(K::parallel, 0, 1, 2, 3, 3.0)}, x).r[0], 0.0);
  CAD_CHECK_EXACT(eval({line2(K::parallel, 0, 1, 3, 2, 3.0)}, x).r[0], 0.0);
}

CAD_TEST(perpendicular) {
  const Eval e = eval({line2(K::perpendicular, 0, 1, 2, 3, 2.0)}, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 1u);
  // (3 * -7 + 4 * 3) / 2
  CAD_CHECK_EXACT(e.r[0], -4.5);
  CAD_CHECK(row_is(e, 0, 8, {{0, 3.5}, {1, -1.5}, {2, -3.5}, {3, 1.5}, {4, -1.5}, {5, -2.0}, {6, 1.5}, {7, 2.0}}));
  const std::vector<double> x = {0.0, 0.0, 2.0, 1.0, 5.0, 5.0, 4.0, 7.0};
  CAD_CHECK_EXACT(eval({line2(K::perpendicular, 0, 1, 2, 3, 3.0)}, x).r[0], 0.0);
}

CAD_TEST(equal) {
  const Eval e = eval({line2(K::equal, 0, 1, 2, 3, 2.0)}, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 1u);
  // (25 - (49 + 9)) / (2 * 2)
  CAD_CHECK_EXACT(e.r[0], -8.25);
  CAD_CHECK(row_is(e, 0, 8, {{0, -1.5}, {1, -2.0}, {2, 1.5}, {3, 2.0}, {4, -3.5}, {5, 1.5}, {6, 3.5}, {7, -1.5}}));
  const std::vector<double> x = {0.0, 0.0, 2.0, 1.0, 5.0, 5.0, 4.0, 7.0};
  CAD_CHECK_EXACT(eval({line2(K::equal, 0, 1, 2, 3, 3.0)}, x).r[0], 0.0);
  // The divisor is 2 * L: L = 0.5 gives four times the residual of L = 2.
  CAD_CHECK_EXACT(eval({line2(K::equal, 0, 1, 2, 3, 0.5)}, kX).r[0], -33.0);
}

CAD_TEST(angle) {
  // c = 0.5, s = 0.75 are not a cosine and a sine; evaluate takes them as given.
  const Eval e = eval({line2(K::angle, 0, 1, 2, 3, 2.0, 0.5, 0.75)}, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 1u);
  // ru = 0.5 * 3 - 0.75 * 4 = -1.5, rv = 0.75 * 3 + 0.5 * 4 = 4.25; (ru * 3 - rv * -7) / 2
  CAD_CHECK_EXACT(e.r[0], 12.625);
  CAD_CHECK(row_is(e, 0, 8,
                   {{0, -3.375}, {1, -0.625}, {2, 3.375}, {3, 0.625}, {4, 2.125}, {5, 0.75}, {6, -2.125}, {7, -0.75}}));
  // c = 1, s = 0 is parallel: the same residual and row as the parallel kind.
  const Eval a0 = eval({line2(K::angle, 0, 1, 2, 3, 2.0, 1.0, 0.0)}, kX);
  const Eval p = eval({line2(K::parallel, 0, 1, 2, 3, 2.0)}, kX);
  CAD_CHECK(a0.ok && a0.r == p.r && a0.jac == p.jac);
  // Counter-clockwise from line 1 to line 2: d1 = (1, 0), d2 at +30 degrees holds, at -30 does not;
  // at +210 degrees (the same line taken the other way) it holds too.
  const double th = 30.0 * 3.14159265358979323846 / 180.0;
  const double c = std::cos(th), sn = std::sin(th);
  const std::vector<double> up = {0.0, 0.0, 1.0, 0.0, 2.0, 2.0, 2.0 + 4.0 * c, 2.0 + 4.0 * sn};
  const std::vector<double> down = {0.0, 0.0, 1.0, 0.0, 2.0, 2.0, 2.0 + 4.0 * c, 2.0 - 4.0 * sn};
  const std::vector<double> back = {0.0, 0.0, 1.0, 0.0, 2.0, 2.0, 2.0 - 4.0 * c, 2.0 - 4.0 * sn};
  const s::Constraint k = line2(K::angle, 0, 1, 2, 3, 2.5, c, sn);
  CAD_CHECK(std::fabs(eval({k}, up).r[0]) < 1e-14);
  CAD_CHECK(std::fabs(eval({k}, back).r[0]) < 1e-14);
  CAD_CHECK(std::fabs(eval({k}, down).r[0]) > 1.0);
  // 90 degrees with c = 0, s = 1 holds for perpendicular lines.
  const std::vector<double> x = {0.0, 0.0, 2.0, 1.0, 5.0, 5.0, 4.0, 7.0};
  CAD_CHECK_EXACT(eval({line2(K::angle, 0, 1, 2, 3, 3.0, 0.0, 1.0)}, x).r[0], 0.0);
}

CAD_TEST(a_shared_point_adds_up) {
  // Lines 0->1 and 1->2: d1 = (3, 4), d2 = (0, -7); point 1 is q of the first and s of the second.
  const Eval e = eval({line2(K::parallel, 0, 1, 1, 2, 1.0)}, kX);
  CAD_REQUIRE(e.ok);
  CAD_CHECK_EXACT(e.r[0], -21.0);
  // u1: dy2 + dy1 = -7 + 4; v1: -dx2 - dx1 = 0 - 3.
  CAD_CHECK(row_is(e, 0, 8, {{0, 7.0}, {1, 0.0}, {2, -3.0}, {3, -3.0}, {4, -4.0}, {5, 3.0}}));
  // Lines 0->1 and 0->3 share their first point: d2 = (-4, 0).
  const Eval f = eval({line2(K::equal, 0, 1, 0, 3, 1.0)}, kX);
  CAD_REQUIRE(f.ok);
  CAD_CHECK_EXACT(f.r[0], (25.0 - 16.0) / 2.0);
  // u0: -dx1 + dx2 = -3 - 4; v0: -dy1 + dy2 = -4 + 0; u3: -dx2 = 4.
  CAD_CHECK(row_is(f, 0, 8, {{0, -7.0}, {1, -4.0}, {2, 3.0}, {3, 4.0}, {6, 4.0}, {7, 0.0}}));
  for (const K kind : {K::parallel, K::perpendicular, K::equal, K::angle}) {
    CAD_CHECK(matches_difference({line2(kind, 0, 1, 1, 2, 1.7, 0.6, 0.8)}, kX));
    CAD_CHECK(matches_difference({line2(kind, 2, 0, 0, 3, 3.1, 0.6, 0.8)}, kX));
  }
}

CAD_TEST(rows_in_order_with_the_older_kinds) {
  const std::vector<s::Constraint> cs = {fixed(0, 1.0, 1.0), line2(K::perpendicular, 0, 1, 2, 3, 2.0),
                                         line2(K::equal, 0, 1, 2, 3, 2.0)};
  const Eval e = eval(cs, kX);
  CAD_REQUIRE(e.ok && e.r.size() == 4u);
  CAD_CHECK_EXACT(e.r[0], 0.0);
  CAD_CHECK_EXACT(e.r[1], 1.0);
  CAD_CHECK_EXACT(e.r[2], -4.5);
  CAD_CHECK_EXACT(e.r[3], -8.25);
  CAD_CHECK(row_is(e, 2, 8, {{0, 3.5}, {1, -1.5}, {2, -3.5}, {3, 1.5}, {4, -1.5}, {5, -2.0}, {6, 1.5}, {7, 2.0}}));
  // Six points, an irregular place: every kind's derivatives agree with a finite difference.
  const std::vector<double> x = {0.3, -1.2, 5.1, 2.2, -2.7, 4.4, 3.3, 3.9, -1.1, -0.4, 6.0, -2.5};
  for (const K kind : {K::parallel, K::perpendicular, K::equal, K::angle}) {
    CAD_CHECK(matches_difference({line2(kind, 0, 1, 4, 5, 2.3, 0.28, 0.96)}, x));
    CAD_CHECK(matches_difference({line2(kind, 3, 2, 5, 1, 0.7, -0.6, 0.8)}, x));
  }
}

CAD_TEST(what_is_refused) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const K kind : {K::parallel, K::perpendicular, K::equal, K::angle}) {
    const std::vector<std::vector<s::Constraint>> bad = {
        {line2(kind, 0, 1, 2, 4, 1.0, 1.0, 0.0)},  // t out of range
        {line2(kind, 0, 1, 4, 2, 1.0, 1.0, 0.0)},  // s out of range
        {line2(kind, 0, 1, 2, 2, 1.0, 1.0, 0.0)},  // a line from a point to itself
        {line2(kind, 0, 0, 2, 3, 1.0, 1.0, 0.0)},
        {line2(kind, 0, 1, 0, 1, 1.0, 1.0, 0.0)},  // the same line twice
        {line2(kind, 0, 1, 1, 0, 1.0, 1.0, 0.0)},  // the same line the other way round
        {line2(kind, 0, 1, 2, 3, 0.0, 1.0, 0.0)},  // L not > 0
        {line2(kind, 0, 1, 2, 3, -1.0, 1.0, 0.0)},
        {line2(kind, 0, 1, 2, 3, inf, 1.0, 0.0)},
        {line2(kind, 0, 1, 2, 3, nan, 1.0, 0.0)},
        {line2(kind, 4, 1, 2, 3, 1.0, 1.0, 0.0)},  // p out of range
        {fixed(0, 1.0, 2.0), line2(kind, 0, 1, 2, 3, 1.0, 1.0, 0.0), line2(kind, 0, 1, 1, 0, 1.0, 1.0, 0.0)},
    };
    for (const auto& cs : bad) {
      std::vector<double> r = {7.0};
      std::vector<double> jac = {8.0, 9.0};
      CAD_CHECK(!s::evaluate(cs, kX, r, jac));
      CAD_CHECK(r == std::vector<double>({7.0}) && jac == std::vector<double>({8.0, 9.0}));
    }
  }
  // An angle's c and s must be finite; the other kinds do not read them.
  for (const auto& cs : std::vector<std::vector<s::Constraint>>{{line2(K::angle, 0, 1, 2, 3, 1.0, nan, 0.0)},
                                                                {line2(K::angle, 0, 1, 2, 3, 1.0, 1.0, inf)}}) {
    std::vector<double> r, jac;
    CAD_CHECK(!s::evaluate(cs, kX, r, jac) && r.empty() && jac.empty());
  }
  for (const K kind : {K::parallel, K::perpendicular, K::equal}) {
    std::vector<double> r, jac;
    CAD_CHECK(s::evaluate(std::vector<s::Constraint>{line2(kind, 0, 1, 2, 3, 1.0, nan, inf)}, kX, r, jac) && r.size() == 1u);
  }
  // Lines that share one point are fine, in any position.
  for (const K kind : {K::parallel, K::perpendicular, K::equal, K::angle}) {
    std::vector<double> r, jac;
    CAD_CHECK(s::evaluate(std::vector<s::Constraint>{line2(kind, 0, 1, 1, 2, 1.0, 1.0, 0.0)}, kX, r, jac));
    CAD_CHECK(s::evaluate(std::vector<s::Constraint>{line2(kind, 0, 1, 2, 0, 1.0, 1.0, 0.0)}, kX, r, jac));
    CAD_CHECK(s::evaluate(std::vector<s::Constraint>{line2(kind, 0, 1, 0, 2, 1.0, 1.0, 0.0)}, kX, r, jac));
  }
}
