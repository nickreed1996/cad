// interval_test.cpp — acceptance tests for T-014: outward-rounded interval arithmetic in
// cad/math/interval.hpp.
//
// Two kinds of check: (1) the fixed formulas, bit for bit (D-004), on hand-picked operands covering
// every sign case; (2) the containment guarantee on random operands, where the exact real result of
// x op y is known through error-free transformations (eft.hpp) or the exact division residual (fma).
#include "cad/math/eft.hpp"
#include "cad/math/interval.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <limits>

using cad::math::Interval;
namespace m = cad::math;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

double dn(double x) { return std::nextafter(x, -kInf); }
double up(double x) { return std::nextafter(x, kInf); }

bool same(Interval a, double lo, double hi) {
  return a.lo == lo && a.hi == hi && std::signbit(a.lo) == std::signbit(lo) &&
         std::signbit(a.hi) == std::signbit(hi);
}

// True when the exact real number hi + lo (a nonoverlapping two-term value) lies in [r.lo, r.hi].
bool contains_exact(Interval r, double hi, double lo) {
  const bool above_lo = r.lo < hi || (r.lo == hi && lo >= 0.0);
  const bool below_hi = hi < r.hi || (hi == r.hi && lo <= 0.0);
  return above_lo && below_hi;
}

Interval random_interval(cad_test::Rng& rng, double range) {
  const double a = rng.uniform(-range, range);
  const double b = rng.uniform(-range, range);
  return a <= b ? Interval{a, b} : Interval{b, a};
}

double random_in(cad_test::Rng& rng, Interval a) {
  // Endpoints themselves are the worst cases, so pick them a third of the time each.
  switch (rng.next_u64() % 3) {
    case 0: return a.lo;
    case 1: return a.hi;
    default: {
      const double x = rng.uniform(a.lo, a.hi);
      return x < a.lo ? a.lo : (x > a.hi ? a.hi : x);
    }
  }
}

}  // namespace

CAD_TEST(next_down_and_up_step_one_double) {
  CAD_CHECK_EXACT(m::next_up(1.0), 1.0 + 0x1.0p-52);
  CAD_CHECK_EXACT(m::next_down(1.0), 1.0 - 0x1.0p-53);
  CAD_CHECK_EXACT(m::next_up(0.0), std::numeric_limits<double>::denorm_min());
  CAD_CHECK_EXACT(m::next_down(0.0), -std::numeric_limits<double>::denorm_min());
  CAD_CHECK_EXACT(m::next_down(-2.0), -2.0 - 0x1.0p-51);
  CAD_CHECK_EXACT(m::next_up(kInf), kInf);
  CAD_CHECK_EXACT(m::next_down(kInf), std::numeric_limits<double>::max());
}

CAD_TEST(point_and_entire_are_exact) {
  CAD_CHECK(same(m::point_interval(0.1), 0.1, 0.1));
  CAD_CHECK(same(m::point_interval(-3.0), -3.0, -3.0));
  CAD_CHECK(same(m::entire_interval(), -kInf, kInf));
  const Interval def{};
  CAD_CHECK(same(def, 0.0, 0.0));
}

CAD_TEST(add_and_subtract_use_the_fixed_formulas) {
  CAD_CHECK(same(Interval{1, 2} + Interval{3, 4}, dn(4.0), up(6.0)));
  CAD_CHECK(same(Interval{0.1, 0.2} + Interval{0.3, 0.7}, dn(0.1 + 0.3), up(0.2 + 0.7)));
  // Subtraction pairs lo with the other's hi.
  CAD_CHECK(same(Interval{1, 2} - Interval{3, 5}, dn(1.0 - 5.0), up(2.0 - 3.0)));
  CAD_CHECK(same(Interval{0.1, 0.25} - Interval{-0.3, 0.05}, dn(0.1 - 0.05), up(0.25 - -0.3)));
  // Overflow: the upper bound stays infinite; a lower bound that overflowed to +inf steps down to max.
  const double big = std::numeric_limits<double>::max();
  const Interval s = Interval{big, big} + Interval{big, big};
  CAD_CHECK_EXACT(s.lo, big);
  CAD_CHECK_EXACT(s.hi, kInf);
}

CAD_TEST(negate_is_exact) {
  CAD_CHECK(same(-Interval{1, 2}, -2.0, -1.0));
  CAD_CHECK(same(-Interval{-0.1, 0.3}, -0.3, 0.1));
}

CAD_TEST(multiply_covers_every_sign_case) {
  CAD_CHECK(same(Interval{2, 3} * Interval{4, 5}, dn(8.0), up(15.0)));
  CAD_CHECK(same(Interval{-3, -2} * Interval{4, 5}, dn(-15.0), up(-8.0)));
  CAD_CHECK(same(Interval{-3, -2} * Interval{-5, -4}, dn(8.0), up(15.0)));
  CAD_CHECK(same(Interval{2, 3} * Interval{-5, 4}, dn(-15.0), up(12.0)));
  CAD_CHECK(same(Interval{-2, 3} * Interval{-5, 4}, dn(-15.0), up(12.0)));
  CAD_CHECK(same(Interval{-2, 3} * Interval{-5, 1}, dn(-15.0), up(10.0)));
  CAD_CHECK(same(Interval{0.1, 0.3} * Interval{0.7, 0.9}, dn(0.1 * 0.7), up(0.3 * 0.9)));
  // Zero products: both signs of zero step to the same subnormal.
  CAD_CHECK(same(Interval{0, 0} * Interval{-1, 1}, -std::numeric_limits<double>::denorm_min(),
                 std::numeric_limits<double>::denorm_min()));
}

CAD_TEST(divide_by_nonzero_intervals_and_by_zero) {
  CAD_CHECK(same(Interval{1, 2} / Interval{4, 8}, dn(0.125), up(0.5)));
  CAD_CHECK(same(Interval{-6, 3} / Interval{-3, -2}, dn(-1.5), up(3.0)));
  CAD_CHECK(same(Interval{1, 2} / Interval{3, 7}, dn(1.0 / 7.0), up(2.0 / 3.0)));
  CAD_CHECK(same(Interval{-1, 2} / Interval{0.5, 4}, dn(-2.0), up(4.0)));
  // A divisor that contains zero, including as an endpoint, gives the entire line.
  CAD_CHECK(same(Interval{1, 2} / Interval{-1, 1}, -kInf, kInf));
  CAD_CHECK(same(Interval{1, 2} / Interval{0, 1}, -kInf, kInf));
  CAD_CHECK(same(Interval{1, 2} / Interval{-1, 0}, -kInf, kInf));
  CAD_CHECK(same(Interval{1, 2} / Interval{0, 0}, -kInf, kInf));
}

CAD_TEST(square_is_tighter_than_self_multiply) {
  CAD_CHECK(same(m::square(Interval{-2, 3}), 0.0, up(9.0)));
  CAD_CHECK(same(m::square(Interval{-3, 2}), 0.0, up(9.0)));
  CAD_CHECK(same(m::square(Interval{0, 0.1}), 0.0, up(0.1 * 0.1)));
  CAD_CHECK(same(m::square(Interval{2, 3}), dn(4.0), up(9.0)));
  CAD_CHECK(same(m::square(Interval{-3, -2}), dn(4.0), up(9.0)));
  CAD_CHECK(same(m::square(Interval{0.1, 0.3}), dn(0.1 * 0.1), up(0.3 * 0.3)));
}

CAD_TEST(hull_and_queries) {
  CAD_CHECK(same(m::hull(Interval{1, 2}, Interval{5, 6}), 1.0, 6.0));
  CAD_CHECK(same(m::hull(Interval{-1, 7}, Interval{0, 3}), -1.0, 7.0));
  CAD_CHECK(same(m::hull(Interval{5, 6}, Interval{1, 2}), 1.0, 6.0));
  CAD_CHECK(same(m::hull(Interval{0, 3}, Interval{-1, 7}), -1.0, 7.0));
  CAD_CHECK(m::contains(Interval{1, 2}, 1.0));
  CAD_CHECK(m::contains(Interval{1, 2}, 2.0));
  CAD_CHECK(m::contains(Interval{1, 2}, 1.5));
  CAD_CHECK(!m::contains(Interval{1, 2}, dn(1.0)));
  CAD_CHECK(!m::contains(Interval{1, 2}, up(2.0)));
  CAD_CHECK(m::certainly_positive(Interval{1e-300, 1}));
  CAD_CHECK(!m::certainly_positive(Interval{0, 1}));
  CAD_CHECK(!m::certainly_positive(Interval{-1, 1}));
  CAD_CHECK(m::certainly_negative(Interval{-1, -1e-300}));
  CAD_CHECK(!m::certainly_negative(Interval{-1, 0}));
  CAD_CHECK(!m::certainly_negative(Interval{-1, 1}));
}

CAD_TEST(results_contain_the_exact_value_for_random_operands) {
  cad_test::Rng rng(0x14a7e5u);
  int failures = 0;
  for (int iter = 0; iter < 100000; ++iter) {
    const double range = iter % 2 == 0 ? 1e3 : 1.0;
    const Interval a = random_interval(rng, range);
    const Interval b = random_interval(rng, range);
    const double x = random_in(rng, a);
    const double y = random_in(rng, b);

    const m::TwoTerm s = m::two_sum(x, y);
    if (!contains_exact(a + b, s.hi, s.lo)) ++failures;
    const m::TwoTerm d = m::two_sum(x, -y);
    if (!contains_exact(a - b, d.hi, d.lo)) ++failures;
    const m::TwoTerm p = m::two_product(x, y);
    if (!contains_exact(a * b, p.hi, p.lo)) ++failures;
    const m::TwoTerm q = m::two_product(x, x);
    if (!contains_exact(m::square(a), q.hi, q.lo)) ++failures;
    if (!(b.lo <= 0.0 && 0.0 <= b.hi)) {
      // r = fl(x / y); the residual x - r*y is exactly representable and fma computes it exactly,
      // so the exact quotient is r + residual / y: above r when residual and y have the same sign.
      const double r = x / y;
      const double residual = std::fma(-r, y, x);
      const double direction = residual == 0.0 ? 0.0 : ((residual > 0.0) == (y > 0.0) ? 1.0 : -1.0);
      if (!contains_exact(a / b, r, direction)) ++failures;
    }
  }
  CAD_CHECK(failures == 0);
}
