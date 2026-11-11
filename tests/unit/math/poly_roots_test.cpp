// poly_roots_test.cpp — acceptance tests for T-059: real roots of a polynomial of degree <= 4 in an
// interval (cad/math/poly_roots.hpp).
//
// - Horner's rule in the stated order, entries above the degree ignored;
// - polynomials with small integer roots: every root is found exactly (the value there is exactly 0,
//   and bisection must land on it), multiple roots once, endpoints included, roots outside excluded;
// - random polynomials from known roots: all found, near the true roots, and each result is either an
//   exact zero or the smaller-|p| end of a sign change between adjacent doubles;
// - huge intervals, degree 0 and 1, the documented tangency limit.
#include "cad/math/poly_roots.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

using cad::math::poly_eval;
using cad::math::poly_roots_in;
using cad::math::PolyRoots;
using Coef = std::array<double, 5>;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

bool is_zero(double x) { return !(x < 0.0) && !(x > 0.0); }
bool same_bits(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

// The coefficients (c[k] of x^k) of lead * prod (x - r[i]) for i < n, multiplied out one factor at
// a time.
Coef from_roots(const double* r, int n, double lead) {
  Coef p{lead, 0.0, 0.0, 0.0, 0.0};
  int deg = 0;
  for (int i = 0; i < n; ++i) {
    Coef q{0.0, 0.0, 0.0, 0.0, 0.0};
    for (int k = 0; k <= deg; ++k) {
      q[static_cast<std::size_t>(k + 1)] += p[static_cast<std::size_t>(k)];
      q[static_cast<std::size_t>(k)] -= r[i] * p[static_cast<std::size_t>(k)];
    }
    p = q;
    ++deg;
  }
  return p;
}

// x is an exact zero of p, or p changes sign between x and a neighbouring double whose |p| is at
// least |p(x)| (bisection ends at two adjacent doubles and returns the one with the smaller |p|).
bool is_bisection_result(const Coef& c, int deg, double x) {
  const double px = poly_eval(c, deg, x);
  if (is_zero(px)) return true;
  const double inf = std::numeric_limits<double>::infinity();
  for (const double n : {std::nextafter(x, -inf), std::nextafter(x, inf)}) {
    const double pn = poly_eval(c, deg, n);
    const bool opposite = is_zero(pn) || ((pn < 0.0) != (px < 0.0));
    if (opposite && std::fabs(px) <= std::fabs(pn)) return true;
  }
  return false;
}

// got has n roots, ascending, each within tol of want (tol 0: the same bits) and each an exact zero or
// a bisection result; entries from n on stay 0.0. Near a root, Horner's rounding can give an exact 0
// at a neighbouring double too, so bisection may stop a few ulps from an integer root: tol covers it.
void check_roots(const Coef& c, int deg, const PolyRoots& got, std::array<double, 4> want, int n,
                 double tol) {
  CAD_CHECK(got.count == n);
  if (got.count != n) return;
  for (int i = 0; i < n; ++i) {
    const double x = got.roots[static_cast<std::size_t>(i)];
    if (tol > 0.0) CAD_CHECK_NEAR(x, want[static_cast<std::size_t>(i)], tol);
    else CAD_CHECK_EXACT(x, want[static_cast<std::size_t>(i)]);
    CAD_CHECK(is_bisection_result(c, deg, x));
    if (i > 0) CAD_CHECK(x > got.roots[static_cast<std::size_t>(i - 1)]);
  }
  for (int i = n; i < 4; ++i) CAD_CHECK_EXACT(got.roots[static_cast<std::size_t>(i)], 0.0);
}

void expect(const Coef& c, int deg, double lo, double hi, std::array<double, 4> want, int n, double tol) {
  check_roots(c, deg, poly_roots_in(c, deg, lo, hi), want, n, tol);
}

}  // namespace

static_assert(noexcept(poly_eval(Coef{}, 0, 0.0)));
static_assert(noexcept(poly_roots_in(Coef{1.0, 0, 0, 0, 0}, 0, 0.0, 1.0)));

CAD_TEST(horner_order) {
  // 3x^2 + 2x + 1 at 2; the 99 above the degree is ignored.
  CAD_CHECK_EXACT(poly_eval(Coef{1.0, 2.0, 3.0, 99.0, 99.0}, 2, 2.0), 17.0);
  CAD_CHECK_EXACT(poly_eval(Coef{7.0, 99.0, 99.0, 99.0, 99.0}, 0, 5.0), 7.0);
  // Random inputs: bit-identical to the Horner recurrence written out.
  Lcg rng{59};
  int bad = 0;
  for (int i = 0; i < 2000; ++i) {
    const Coef c{rng.uniform() * 10, rng.uniform() * 10, rng.uniform() * 10, rng.uniform() * 10, rng.uniform() * 10};
    const double x = rng.uniform() * 7;
    const double want = (((c[4] * x + c[3]) * x + c[2]) * x + c[1]) * x + c[0];
    const double want3 = ((c[3] * x + c[2]) * x + c[1]) * x + c[0];
    bad += same_bits(poly_eval(c, 4, x), want) ? 0 : 1;
    bad += same_bits(poly_eval(c, 3, x), want3) ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
}

CAD_TEST(integer_roots_exact) {
  // (x-1)(x-2)(x-3)(x-4) = x^4 - 10x^3 + 35x^2 - 50x + 24.
  const Coef q{24.0, -50.0, 35.0, -10.0, 1.0};
  expect(q, 4, -10.0, 10.0, {1.0, 2.0, 3.0, 4.0}, 4, 1e-12);
  expect(q, 4, 2.0, 3.0, {2.0, 3.0, 0.0, 0.0}, 2, 0.0);  // both endpoints
  expect(q, 4, 2.5, 10.0, {3.0, 4.0, 0.0, 0.0}, 2, 1e-12);
  expect(q, 4, -10.0, 0.5, {0.0, 0.0, 0.0, 0.0}, 0, 0.0);
  expect(q, 4, 3.5, 3.75, {0.0, 0.0, 0.0, 0.0}, 0, 0.0);
  // Negated: same roots.
  expect(Coef{-24.0, 50.0, -35.0, 10.0, -1.0}, 4, -10.0, 10.0, {1.0, 2.0, 3.0, 4.0}, 4, 1e-12);
  // Huge interval: values overflow to infinity far out, signs still right.
  expect(q, 4, -1e300, 1e300, {1.0, 2.0, 3.0, 4.0}, 4, 1e-12);
  expect(Coef{-15.0, -2.0, 1.0, 0.0, 0.0}, 2, -1e300, 1e300, {-3.0, 5.0, 0.0, 0.0}, 2, 0.0);
  // Cubic x^3 - x: -1, 0, 1.
  {
    const PolyRoots r = poly_roots_in(Coef{0.0, -1.0, 0.0, 1.0, 0.0}, 3, -4.0, 4.0);
    CAD_CHECK(r.count == 3);
    CAD_CHECK_EXACT(r.roots[0], -1.0);
    CAD_CHECK(is_zero(r.roots[1]));
    CAD_CHECK_EXACT(r.roots[2], 1.0);
  }
}

CAD_TEST(multiple_roots_once) {
  // (x-1)^2 (x-3)(x+2) = x^4 - 3x^3 - 3x^2 + 11x - 6.
  expect(Coef{-6.0, 11.0, -3.0, -3.0, 1.0}, 4, -5.0, 5.0, {-2.0, 1.0, 3.0, 0.0}, 3, 0.0);
  // (x-2)^3 (x+1) = x^4 - 5x^3 + 6x^2 + 4x - 8.
  expect(Coef{-8.0, 4.0, 6.0, -5.0, 1.0}, 4, -5.0, 5.0, {-1.0, 2.0, 0.0, 0.0}, 2, 0.0);
  // (x-1)^4.
  expect(Coef{1.0, -4.0, 6.0, -4.0, 1.0}, 4, -5.0, 5.0, {1.0, 0.0, 0.0, 0.0}, 1, 0.0);
  // (x-1)^2 with the double root at either endpoint.
  expect(Coef{1.0, -2.0, 1.0, 0.0, 0.0}, 2, 1.0, 5.0, {1.0, 0.0, 0.0, 0.0}, 1, 0.0);
  expect(Coef{1.0, -2.0, 1.0, 0.0, 0.0}, 2, -5.0, 1.0, {1.0, 0.0, 0.0, 0.0}, 1, 0.0);
}

CAD_TEST(low_degree_and_no_roots) {
  expect(Coef{5.0, 0, 0, 0, 0}, 0, -1.0, 1.0, {0.0, 0.0, 0.0, 0.0}, 0, 0.0);
  expect(Coef{-1.0, 2.0, 0, 0, 0}, 1, -1.0, 1.0, {0.5, 0.0, 0.0, 0.0}, 1, 0.0);
  expect(Coef{-1.0, 2.0, 0, 0, 0}, 1, 0.75, 1.0, {0.0, 0.0, 0.0, 0.0}, 0, 0.0);
  expect(Coef{1.0, 0, 0, 0, 1.0}, 4, -10.0, 10.0, {0.0, 0.0, 0.0, 0.0}, 0, 0.0);
  expect(Coef{1.0, 0, 1.0, 0, 0}, 2, -10.0, 10.0, {0.0, 0.0, 0.0, 0.0}, 0, 0.0);
  // 1 - 3x: one root near 1/3, a bisection result.
  const Coef lin{1.0, -3.0, 0, 0, 0};
  const PolyRoots r = poly_roots_in(lin, 1, -2.0, 2.0);
  CAD_CHECK(r.count == 1);
  CAD_CHECK_NEAR(r.roots[0], 1.0 / 3.0, 1e-15);
  CAD_CHECK(is_bisection_result(lin, 1, r.roots[0]));
}

CAD_TEST(random_polynomials) {
  Lcg rng{2059};
  int bad = 0;
  int tried = 0;
  for (int i = 0; i < 3000; ++i) {
    const int deg = 1 + i % 4;
    // Distinct roots, at least 0.5 apart, in [-10, 10].
    std::array<double, 4> r{};
    int n = 0;
    while (n < deg) {
      const double x = rng.uniform() * 10.0;
      bool ok = true;
      for (int k = 0; k < n; ++k) ok = ok && std::fabs(x - r[static_cast<std::size_t>(k)]) >= 0.5;
      if (ok) r[static_cast<std::size_t>(n++)] = x;
    }
    for (int a = 0; a < n; ++a)  // sort
      for (int b = a + 1; b < n; ++b)
        if (r[static_cast<std::size_t>(b)] < r[static_cast<std::size_t>(a)]) {
          const double t = r[static_cast<std::size_t>(a)];
          r[static_cast<std::size_t>(a)] = r[static_cast<std::size_t>(b)];
          r[static_cast<std::size_t>(b)] = t;
        }
    const double lead = (rng.uniform() < 0.0 ? -1.0 : 1.0) * (0.25 + (rng.uniform() + 1.0) * 2.0);
    const Coef c = from_roots(r.data(), n, lead);
    ++tried;
    // Whole range: all found, in order, close, and each a bisection result.
    const PolyRoots got = poly_roots_in(c, deg, -20.0, 20.0);
    if (got.count != deg) {
      ++bad;
      continue;
    }
    for (int k = 0; k < deg; ++k) {
      const double x = got.roots[static_cast<std::size_t>(k)];
      bad += std::fabs(x - r[static_cast<std::size_t>(k)]) <= 1e-9 ? 0 : 1;
      bad += is_bisection_result(c, deg, x) ? 0 : 1;
      if (k > 0) bad += x > got.roots[static_cast<std::size_t>(k - 1)] ? 0 : 1;
    }
    // A random sub-interval: exactly the roots inside (none within 1e-6 of an end, to stay clear of
    // rounding), each close to its true root.
    const double lo = rng.uniform() * 12.0;
    const double hi = lo + (rng.uniform() + 1.0) * 6.0;
    int inside = 0;
    bool clear = true;
    for (int k = 0; k < deg; ++k) {
      const double x = r[static_cast<std::size_t>(k)];
      inside += lo < x && x < hi ? 1 : 0;
      clear = clear && std::fabs(x - lo) > 1e-6 && std::fabs(x - hi) > 1e-6;
    }
    if (clear) {
      const PolyRoots sub = poly_roots_in(c, deg, lo, hi);
      bad += sub.count == inside ? 0 : 1;
      for (int k = 0; k < sub.count; ++k) {
        const double x = sub.roots[static_cast<std::size_t>(k)];
        bool near = false;
        for (int j = 0; j < deg; ++j) near = near || std::fabs(x - r[static_cast<std::size_t>(j)]) <= 1e-9;
        bad += near && is_bisection_result(c, deg, x) ? 0 : 1;
      }
    }
  }
  CAD_CHECK(tried == 3000);
  CAD_CHECK(bad == 0);
}

CAD_TEST(widely_spread_roots) {
  // Roots 1e-3, 1, 1e3, 1e6: found to a relative 1e-12 each.
  const double r[4] = {1e-3, 1.0, 1e3, 1e6};
  const Coef c = from_roots(r, 4, 1.0);
  const PolyRoots got = poly_roots_in(c, 4, -1.0, 2e6);
  CAD_CHECK(got.count == 4);
  for (int k = 0; k < got.count && k < 4; ++k) {
    CAD_CHECK_NEAR(got.roots[static_cast<std::size_t>(k)] / r[k], 1.0, 1e-12);
    CAD_CHECK(is_bisection_result(c, 4, got.roots[static_cast<std::size_t>(k)]));
  }
}

CAD_TEST(tangency_limit) {
  // (x^2 - 2)^2: double roots at +-sqrt(2), where the computed value need not be exactly 0. Whatever
  // is reported must be at those roots; it may be nothing (the documented limit).
  const PolyRoots got = poly_roots_in(Coef{4.0, 0.0, -4.0, 0.0, 1.0}, 4, -3.0, 3.0);
  CAD_CHECK(got.count <= 2);
  for (int k = 0; k < got.count; ++k)
    CAD_CHECK_NEAR(std::fabs(got.roots[static_cast<std::size_t>(k)]), std::sqrt(2.0), 1e-7);
}

CAD_TEST(reproducible_bits) {
  // The bisection path is fixed (midpoint 0.5 * (l + h), Horner's order), so so are the doubles it
  // stops on. Here the value is exactly 0 a few ulps from each integer root, and these are the ones
  // the stated algorithm reaches.
  const Coef q{24.0, -50.0, 35.0, -10.0, 1.0};
  check_roots(q, 4, poly_roots_in(q, 4, -10.0, 10.0),
              {0x1.0000000000001p+0, 0x1.ffffffffffffbp+0, 0x1.8000000000006p+1, 0x1.ffffffffffff6p+1}, 4, 0.0);
  // 1 - 3x on [-2, 2].
  const PolyRoots lin = poly_roots_in(Coef{1.0, -3.0, 0, 0, 0}, 1, -2.0, 2.0);
  CAD_CHECK(lin.count == 1);
  CAD_CHECK_EXACT(lin.roots[0], 0x1.5555555555556p-2);
  // Clustered roots 0.2, 0.9, 1.7, 2.8 (lead 1.5): the first root's bits differ if the midpoint is
  // computed as l + 0.5 * (h - l) instead.
  const double r[4] = {0.2, 0.9, 1.7, 2.8};
  const Coef c = from_roots(r, 4, 1.5);
  check_roots(c, 4, poly_roots_in(c, 4, -20.0, 20.0),
              {0x1.999999999999dp-3, 0x1.cccccccccccb8p-1, 0x1.b33333333334cp+0, 0x1.666666666665ap+1}, 4, 0.0);
}
