// roots_test.cpp — acceptance tests for T-021: quadratic roots in cad/math/roots.hpp.
//
// Three kinds of checks:
// - exact cases: integer roots small enough that every step of the fixed formulas is exact, so the
//   roots must come out exactly (random, thousands of them);
// - the two cancellation hazards: Kahan's near-double-root example, where the naive discriminant is 0
//   but the true one is 7.5625, and x^2 - 1e8 x + 1, whose small root the naive formula destroys;
// - pinned bits for fixed inputs (D-004: the formulas are fixed, so the output bits are too). The
//   pinned values were checked against the true roots computed in exact rational arithmetic: each is
//   the correctly rounded root or one ulp from it.
#include "cad/math/roots.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>

using cad::math::QuadraticRoots;
using cad::math::quadratic_discriminant;
using cad::math::solve_quadratic;

namespace {

bool same(double x, double y) { return !(x < y) && !(y < x); }

struct Lcg {
  std::uint64_t s;
  std::int64_t next(std::int64_t lo, std::int64_t hi) {  // uniform-ish in [lo, hi]
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    const auto span = static_cast<std::uint64_t>(hi - lo + 1);
    return lo + static_cast<std::int64_t>((s >> 17) % span);
  }
};

}  // namespace

CAD_TEST(defaults) {
  const QuadraticRoots r;
  CAD_CHECK(r.count == 0);
  CAD_CHECK_EXACT(r.roots[0], 0.0);
  CAD_CHECK_EXACT(r.roots[1], 0.0);
}

CAD_TEST(simple_two_roots_ascending) {
  const QuadraticRoots r = solve_quadratic(1.0, -3.0, 2.0);  // (x - 1)(x - 2)
  CAD_CHECK(r.count == 2);
  CAD_CHECK_EXACT(r.roots[0], 1.0);
  CAD_CHECK_EXACT(r.roots[1], 2.0);
  const QuadraticRoots n = solve_quadratic(-1.0, 0.0, 4.0);  // negative a: -x^2 + 4
  CAD_CHECK(n.count == 2);
  CAD_CHECK_EXACT(n.roots[0], -2.0);
  CAD_CHECK_EXACT(n.roots[1], 2.0);
  const QuadraticRoots z = solve_quadratic(1.0, -3.0, 0.0);  // x(x - 3): c = 0 gives the root 0
  CAD_CHECK(z.count == 2);
  CAD_CHECK_EXACT(z.roots[0], 0.0);
  CAD_CHECK_EXACT(z.roots[1], 3.0);
  const QuadraticRoots p = solve_quadratic(2.0, 10.0, 12.0);  // 2(x + 2)(x + 3), b > 0
  CAD_CHECK(p.count == 2);
  CAD_CHECK_EXACT(p.roots[0], -3.0);
  CAD_CHECK_EXACT(p.roots[1], -2.0);
}

CAD_TEST(no_real_roots_and_double_root) {
  const QuadraticRoots none = solve_quadratic(1.0, 0.0, 1.0);
  CAD_CHECK(none.count == 0);
  CAD_CHECK_EXACT(none.roots[0], 0.0);
  CAD_CHECK_EXACT(none.roots[1], 0.0);
  const QuadraticRoots dbl = solve_quadratic(1.0, -2.0, 1.0);
  CAD_CHECK(dbl.count == 1);
  CAD_CHECK_EXACT(dbl.roots[0], 1.0);
  CAD_CHECK_EXACT(dbl.roots[1], 0.0);  // unused entry stays 0.0
  const QuadraticRoots dbl2 = solve_quadratic(4.0, 12.0, 9.0);  // (2x + 3)^2
  CAD_CHECK(dbl2.count == 1);
  CAD_CHECK_EXACT(dbl2.roots[0], -1.5);
  const QuadraticRoots zero = solve_quadratic(5.0, 0.0, 0.0);  // 5 x^2: double root at 0
  CAD_CHECK(zero.count == 1);
  CAD_CHECK(same(zero.roots[0], 0.0));  // -0.0 or 0.0 both compare equal here
}

CAD_TEST(linear_and_constant_cases) {
  const QuadraticRoots lin = solve_quadratic(0.0, 2.0, -3.0);
  CAD_CHECK(lin.count == 1);
  CAD_CHECK_EXACT(lin.roots[0], 1.5);
  CAD_CHECK_EXACT(lin.roots[1], 0.0);
  const QuadraticRoots neg_zero_a = solve_quadratic(-0.0, 4.0, 1.0);  // -0.0 is 0 too
  CAD_CHECK(neg_zero_a.count == 1);
  CAD_CHECK_EXACT(neg_zero_a.roots[0], -0.25);
  const QuadraticRoots none = solve_quadratic(0.0, 0.0, 7.0);
  CAD_CHECK(none.count == 0);
  const QuadraticRoots none2 = solve_quadratic(0.0, -0.0, -7.0);
  CAD_CHECK(none2.count == 0);
  const QuadraticRoots all = solve_quadratic(0.0, 0.0, 0.0);
  CAD_CHECK(all.count == -1);
  CAD_CHECK_EXACT(all.roots[0], 0.0);
  CAD_CHECK_EXACT(all.roots[1], 0.0);
}

CAD_TEST(random_integer_roots_are_exact) {
  // a = k, roots r1, r2 integers: b = -k (r1 + r2), c = k r1 r2. With |k| <= 64 and |r| <= 2^19,
  // b^2 < 2^53 and 4ac < 2^53, so the discriminant, its square root, q and both quotients are exact.
  Lcg rng{12345};
  int wrong = 0;
  for (int i = 0; i < 20000; ++i) {
    std::int64_t k = rng.next(-64, 64);
    if (k == 0) {
      k = 1;
    }
    const std::int64_t r1 = rng.next(-(1 << 19), 1 << 19);
    const std::int64_t r2 = (i % 10 == 0) ? r1 : rng.next(-(1 << 19), 1 << 19);  // some double roots
    const auto a = static_cast<double>(k);
    const auto b = static_cast<double>(-k * (r1 + r2));
    const auto c = static_cast<double>(k * r1 * r2);
    const QuadraticRoots r = solve_quadratic(a, b, c);
    const auto lo = static_cast<double>(r1 < r2 ? r1 : r2);
    const auto hi = static_cast<double>(r1 < r2 ? r2 : r1);
    if (r1 == r2) {
      wrong += (r.count == 1 && same(r.roots[0], lo) && same(r.roots[1], 0.0)) ? 0 : 1;
    } else {
      wrong += (r.count == 2 && same(r.roots[0], lo) && same(r.roots[1], hi)) ? 0 : 1;
    }
  }
  CAD_CHECK(wrong == 0);
}

CAD_TEST(discriminant_kahan_example) {
  // Kahan's example: b*b and 4*a*c round to the same double, so the naive discriminant is 0, while
  // the exact value is 7.5625. The corrected one recovers it exactly.
  const double a = 94906265.625;
  const double b = -189812534.0;
  const double c = 94906268.375;
  CAD_CHECK_EXACT(b * b - (4.0 * a) * c, 0.0);  // the hazard is real in this build
  CAD_CHECK_EXACT(quadratic_discriminant(a, b, c), 7.5625);
  const QuadraticRoots r = solve_quadratic(a, b, c);
  CAD_CHECK(r.count == 2);  // naive: a double root
  CAD_CHECK_EXACT(r.roots[0], 1.0);
  CAD_CHECK_EXACT(r.roots[1], 0x1.0000007c73673p+0);  // 1.000000028975958..., correctly rounded
}

CAD_TEST(discriminant_plain_cases) {
  CAD_CHECK_EXACT(quadratic_discriminant(1.0, -3.0, 2.0), 1.0);
  CAD_CHECK_EXACT(quadratic_discriminant(1.0, 0.0, 1.0), -4.0);
  CAD_CHECK_EXACT(quadratic_discriminant(3.0, -7.0, 2.0), 25.0);
  CAD_CHECK_EXACT(quadratic_discriminant(0.0, 5.0, 3.0), 25.0);
  CAD_CHECK_EXACT(quadratic_discriminant(1.0, -2.0, 1.0), 0.0);
  // Corrected branch: b2 = 2^27 + 1, so b2^2 = 2^54 + 2^28 + 1 needs 55 bits and rounds to
  // 2^54 + 2^28 = 4 * c3 exactly; the naive difference is 0, the exact one is 1.
  const double b2 = 134217729.0;         // 2^27 + 1
  const double c3 = 4503599694479360.0;  // 2^52 + 2^26
  CAD_CHECK_EXACT(b2 * b2 - 4.0 * c3, 0.0);
  CAD_CHECK_EXACT(quadratic_discriminant(1.0, b2, c3), 1.0);
  CAD_CHECK_EXACT(quadratic_discriminant(-1.0, b2, -c3), 1.0);
  // No cancellation (p + q < 3 |d|): the plain p - q is returned, which here differs in the last bit
  // from what the corrected formula would give (0x1.9ef77f27fe4bcp-2), so the branch condition matters.
  CAD_CHECK_EXACT(quadratic_discriminant(-0.09, -0.859, -0.924), 0x1.9ef77f27fe4bdp-2);
  CAD_CHECK_EXACT(quadratic_discriminant(1.047, 2.026, 2.593), -0x1.b04ec636b0962p+2);
}

CAD_TEST(small_root_survives_cancellation) {
  // x^2 - 1e8 x + 1: roots ~1e8 and ~1e-8. The naive (-b - sqrt(d)) / 2a for the small root subtracts
  // two numbers near 1e8 and keeps about half its digits; c / q keeps all of them.
  const QuadraticRoots r = solve_quadratic(1.0, -1e8, 1.0);
  CAD_CHECK(r.count == 2);
  CAD_CHECK_EXACT(r.roots[0], 0x1.5798ee2308c3ap-27);  // correctly rounded 1.00000000000000020e-8
  CAD_CHECK_EXACT(r.roots[1], 0x1.7d78400000000p+26);  // 1e8 (true root is 1 ulp below)
  const double naive_small = (1e8 - std::sqrt(1e16 - 4.0)) / 2.0;
  CAD_CHECK(!same(naive_small, r.roots[0]));  // the hazard is real
  // Mirror: positive b.
  const QuadraticRoots m = solve_quadratic(1.0, 1e8, 1.0);
  CAD_CHECK(m.count == 2);
  CAD_CHECK_EXACT(m.roots[0], -0x1.7d78400000000p+26);
  CAD_CHECK_EXACT(m.roots[1], -0x1.5798ee2308c3ap-27);
}

CAD_TEST(pinned_bits) {
  // b = 0: copysign(s, +0.0) is +s, so q = -s / 2, x1 = q / a is the negative root.
  const QuadraticRoots r = solve_quadratic(1.0, 0.0, -2.0);
  CAD_CHECK(r.count == 2);
  CAD_CHECK_EXACT(r.roots[0], -0x1.6a09e667f3bcdp+0);  // -sqrt(2), correctly rounded
  CAD_CHECK_EXACT(r.roots[1], 0x1.6a09e667f3bccp+0);   // c / q: one ulp below sqrt(2)
  const QuadraticRoots t = solve_quadratic(3.0, -7.0, 2.0);
  CAD_CHECK(t.count == 2);
  CAD_CHECK_EXACT(t.roots[0], 0x1.5555555555555p-2);  // 1/3
  CAD_CHECK_EXACT(t.roots[1], 2.0);
  const QuadraticRoots u = solve_quadratic(0.1, 0.7, 0.3);
  CAD_CHECK(u.count == 2);
  CAD_CHECK_EXACT(u.roots[0], -0x1.a2a5fd9b1ee1bp+2);  // true root: 1 ulp more negative
  CAD_CHECK_EXACT(u.roots[1], -0x1.d5a0264e11e36p-2);  // true root: 1 ulp less negative
}
