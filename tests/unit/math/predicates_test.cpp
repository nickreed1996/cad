// predicates_test.cpp — acceptance tests for T-008: exact 2D orientation in cad/math/predicates.hpp.
//
// Oracle: coordinates are integers below 2^52, so they are exact in double and in int64. The
// orientation determinant
//   ax*by - ax*cy + bx*cy - bx*ay + cx*ay - cx*by
// is then an integer below 6 * 2^104 in magnitude, which this file computes exactly with a small
// portable 128-bit integer (no compiler extensions). Nearly collinear inputs are built so that the
// determinant is tiny while the products are huge; plain double arithmetic gets many of them wrong,
// and the test checks that it does, so the cases really are hard.
#include "cad/math/point2.hpp"
#include "cad/math/predicates.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>

using cad::math::Point2;
namespace m = cad::math;

namespace {

// Two's-complement 128-bit integer.
struct I128 {
  std::uint64_t hi = 0;
  std::uint64_t lo = 0;
};

I128 add(I128 a, I128 b) {
  const std::uint64_t lo = a.lo + b.lo;
  const std::uint64_t carry = lo < a.lo ? 1u : 0u;
  return I128{a.hi + b.hi + carry, lo};
}

I128 negate(I128 a) { return add(I128{~a.hi, ~a.lo}, I128{0, 1}); }

// Exact product of two integers with |a|, |b| < 2^63.
I128 mul(std::int64_t a, std::int64_t b) {
  const bool negative = (a < 0) != (b < 0);
  const std::uint64_t ua = static_cast<std::uint64_t>(a < 0 ? -a : a);
  const std::uint64_t ub = static_cast<std::uint64_t>(b < 0 ? -b : b);
  const std::uint64_t mask = 0xFFFFFFFFu;
  const std::uint64_t a0 = ua & mask, a1 = ua >> 32, b0 = ub & mask, b1 = ub >> 32;
  const std::uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
  const std::uint64_t mid = (p00 >> 32) + (p01 & mask) + (p10 & mask);
  const I128 r{p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32), (p00 & mask) | (mid << 32)};
  return negative ? negate(r) : r;
}

int sign_of(I128 a) {
  if ((a.hi >> 63) != 0) return -1;
  return (a.hi | a.lo) != 0 ? 1 : 0;
}

struct IPoint {
  std::int64_t x;
  std::int64_t y;
};

int oracle(IPoint a, IPoint b, IPoint c) {
  I128 d = mul(a.x, b.y);
  d = add(d, negate(mul(a.x, c.y)));
  d = add(d, mul(b.x, c.y));
  d = add(d, negate(mul(b.x, a.y)));
  d = add(d, mul(c.x, a.y));
  d = add(d, negate(mul(c.x, b.y)));
  return sign_of(d);
}

Point2 to_point(IPoint p) { return Point2{static_cast<double>(p.x), static_cast<double>(p.y)}; }

std::int64_t rand_int(cad_test::Rng& rng, int bits) {
  const std::int64_t v = static_cast<std::int64_t>(rng.next_u64() >> (64 - bits));
  return (rng.next_u64() & 1u) != 0 ? -v : v;
}

// The obvious non-robust formula, for checking that the hard cases are hard.
int naive(Point2 a, Point2 b, Point2 c) {
  const double det = (a.x - c.x) * (b.y - c.y) - (a.y - c.y) * (b.x - c.x);
  return det > 0.0 ? 1 : (det < 0.0 ? -1 : 0);
}

// Nearly collinear triple: b = a + d, c = a + t*d + small perturbation; |coordinates| < 2^52.
void near_collinear(cad_test::Rng& rng, IPoint& a, IPoint& b, IPoint& c) {
  a = IPoint{rand_int(rng, 50), rand_int(rng, 50)};
  const IPoint d{rand_int(rng, 24), rand_int(rng, 24)};
  const std::int64_t t = rand_int(rng, 24);
  b = IPoint{a.x + d.x, a.y + d.y};
  c = IPoint{a.x + t * d.x + rand_int(rng, 2) % 2, a.y + t * d.y + rand_int(rng, 2) % 2};
}

}  // namespace

CAD_TEST(oracle_self_check) {
  // The 128-bit helper against values small enough to check in int64.
  CAD_CHECK(oracle(IPoint{0, 0}, IPoint{1, 0}, IPoint{0, 1}) == 1);
  CAD_CHECK(oracle(IPoint{0, 0}, IPoint{0, 1}, IPoint{1, 0}) == -1);
  CAD_CHECK(oracle(IPoint{0, 0}, IPoint{1, 1}, IPoint{2, 2}) == 0);
  const I128 big = mul(std::int64_t{1} << 52, std::int64_t{1} << 52);  // 2^104
  CAD_CHECK(big.hi == (std::uint64_t{1} << 40) && big.lo == 0);
  CAD_CHECK(sign_of(add(big, negate(big))) == 0);
  CAD_CHECK(sign_of(negate(big)) == -1);
}

CAD_TEST(simple_orientations) {
  const Point2 o{0.0, 0.0};
  const Point2 x{1.0, 0.0};
  const Point2 y{0.0, 1.0};
  CAD_CHECK(m::orient2d(o, x, y) == 1);    // counter-clockwise: y is left of o->x
  CAD_CHECK(m::orient2d(o, y, x) == -1);   // clockwise
  CAD_CHECK(m::orient2d(o, x, Point2{2.0, 0.0}) == 0);
  CAD_CHECK(m::orient2d(o, o, y) == 0);    // repeated point
  CAD_CHECK(m::orient2d_exact(o, x, y) == 1);
  CAD_CHECK(m::orient2d_exact(o, y, x) == -1);
  CAD_CHECK(m::orient2d_exact(o, x, Point2{2.0, 0.0}) == 0);
}

CAD_TEST(inexact_coordinate_differences) {
  // a.x - c.x = 2^53 + 1 is not representable and rounds to 2^53. The true determinant is
  //   (2^53 + 1) * 1 - 1 * (2^52 + 2^52) = 1  (counter-clockwise),
  // but any version that rounds the differences first gets 2^53 - 2^53 = 0. orient2d_exact must
  // work from the original coordinates.
  const IPoint a{(std::int64_t{1} << 52) + 1, 1};
  const IPoint b{std::int64_t{1} << 52, 1};
  const IPoint c{-(std::int64_t{1} << 52), 0};
  CAD_REQUIRE(oracle(a, b, c) == 1);
  CAD_CHECK(m::orient2d_exact(to_point(a), to_point(b), to_point(c)) == 1);
  CAD_CHECK(m::orient2d(to_point(a), to_point(b), to_point(c)) == 1);
  CAD_CHECK(m::orient2d(to_point(b), to_point(c), to_point(a)) == 1);
  CAD_CHECK(m::orient2d(to_point(b), to_point(a), to_point(c)) == -1);
}

CAD_TEST(classroom_example_grid) {
  // Kettner, Mehlhorn, Pion, Schirra, Yap, "Classroom examples of robustness problems in geometric
  // computations" (2008): points (0.5 + i*u, 0.5 + j*u), u = 2^-53, against the line through
  // (12, 12) and (24, 24). Scaled by 2^53 to integers so the oracle applies. The coordinate
  // differences round, and plain double arithmetic returns wrong non-zero signs for many points.
  const std::int64_t two52 = std::int64_t{1} << 52;
  const std::int64_t two53 = std::int64_t{1} << 53;
  const IPoint b{12 * two53, 12 * two53};
  const IPoint c{24 * two53, 24 * two53};
  int naive_flipped = 0;
  for (std::int64_t i = 0; i < 256; ++i) {
    for (std::int64_t j = 0; j < 256; ++j) {
      // The grid point goes last, so the naive formula subtracts it from both others, as in the paper.
      const IPoint a{two52 + i, two52 + j};
      const int want = oracle(b, c, a);
      const int n = naive(to_point(b), to_point(c), to_point(a));
      if (n != 0 && n != want) ++naive_flipped;
      CAD_CHECK(m::orient2d(to_point(b), to_point(c), to_point(a)) == want);
      CAD_CHECK(m::orient2d_exact(to_point(b), to_point(c), to_point(a)) == want);
    }
  }
  CAD_CHECK(naive_flipped > 100);  // plain doubles really do get the sign wrong here
}

CAD_TEST(random_points_match_oracle) {
  cad_test::Rng rng(80);
  for (int i = 0; i < 20000; ++i) {
    const IPoint a{rand_int(rng, 52), rand_int(rng, 52)};
    const IPoint b{rand_int(rng, 52), rand_int(rng, 52)};
    const IPoint c{rand_int(rng, 52), rand_int(rng, 52)};
    const int want = oracle(a, b, c);
    CAD_CHECK(m::orient2d_exact(to_point(a), to_point(b), to_point(c)) == want);
    CAD_CHECK(m::orient2d(to_point(a), to_point(b), to_point(c)) == want);
  }
}

CAD_TEST(nearly_collinear_points_match_oracle) {
  cad_test::Rng rng(81);
  int naive_wrong = 0;
  int zeros = 0;
  for (int i = 0; i < 50000; ++i) {
    IPoint a, b, c;
    near_collinear(rng, a, b, c);
    const int want = oracle(a, b, c);
    const Point2 pa = to_point(a), pb = to_point(b), pc = to_point(c);
    if (want == 0) ++zeros;
    if (naive(pa, pb, pc) != want) ++naive_wrong;
    CAD_CHECK(m::orient2d_exact(pa, pb, pc) == want);
    CAD_CHECK(m::orient2d(pa, pb, pc) == want);
  }
  // The cases are genuinely hard: plain double arithmetic fails on many of them, and many are
  // exactly collinear.
  CAD_CHECK(naive_wrong > 1000);
  CAD_CHECK(zeros > 1000);
}

CAD_TEST(permutations_are_consistent) {
  cad_test::Rng rng(82);
  for (int i = 0; i < 10000; ++i) {
    IPoint a, b, c;
    near_collinear(rng, a, b, c);
    const Point2 pa = to_point(a), pb = to_point(b), pc = to_point(c);
    const int s = m::orient2d(pa, pb, pc);
    CAD_CHECK(m::orient2d(pb, pc, pa) == s);   // cyclic shift keeps the sign
    CAD_CHECK(m::orient2d(pc, pa, pb) == s);
    CAD_CHECK(m::orient2d(pb, pa, pc) == -s);  // swapping two points flips it
    CAD_CHECK(m::orient2d(pa, pc, pb) == -s);
  }
}

CAD_TEST(power_of_two_scaling_keeps_the_answer) {
  // Fractional coordinates: dividing every coordinate by 2^40 is exact and cannot change the sign.
  cad_test::Rng rng(83);
  for (int i = 0; i < 10000; ++i) {
    IPoint a, b, c;
    near_collinear(rng, a, b, c);
    const int want = oracle(a, b, c);
    const auto scaled = [](IPoint p) {
      return Point2{std::ldexp(static_cast<double>(p.x), -40), std::ldexp(static_cast<double>(p.y), -40)};
    };
    CAD_CHECK(m::orient2d(scaled(a), scaled(b), scaled(c)) == want);
    CAD_CHECK(m::orient2d_exact(scaled(a), scaled(b), scaled(c)) == want);
  }
}
