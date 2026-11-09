// eft_test.cpp — acceptance tests for T-005: error-free transformations in cad/math/eft.hpp.
//
// An error-free transformation returns the rounded result hi and the exact rounding error lo, so
// hi + lo equals the real-number result exactly. Oracles used here:
//   - two_product: std::fma(a, b, -hi) is the exact error of a product (fma rounds once and the
//     error is representable), so it is an independent check of the Veltkamp/Dekker method.
//   - two_sum: fast_two_sum with the arguments ordered by magnitude is exact (Dekker), and the two
//     algorithms are different, so they check each other; plus hand-worked exact cases.
#include "cad/math/eft.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <type_traits>

namespace m = cad::math;

namespace {

static_assert(std::is_trivially_copyable_v<m::TwoTerm>);
static_assert(sizeof(m::TwoTerm) == 2 * sizeof(double));

// The functions are usable at compile time.
static_assert(m::two_sum(1.0, 0x1.0p-60).hi == 1.0);
static_assert(m::two_sum(1.0, 0x1.0p-60).lo == 0x1.0p-60);
static_assert(m::two_product(1.0 + 0x1.0p-30, 1.0 + 0x1.0p-30).lo == 0x1.0p-60);

// Random double with a random exponent in [2^-e, 2^e] and random sign.
double random_double(cad_test::Rng& rng, int e) {
  const double mant = rng.uniform(1.0, 2.0);
  const int exp = static_cast<int>(rng.next_u64() % static_cast<unsigned>(2 * e + 1)) - e;
  const double v = std::ldexp(mant, exp);
  return (rng.next_u64() & 1u) != 0 ? -v : v;
}

}  // namespace

CAD_TEST(two_sum_exact_cases) {
  m::TwoTerm r = m::two_sum(1.0, 0x1.0p-60);
  CAD_CHECK_EXACT(r.hi, 1.0);
  CAD_CHECK_EXACT(r.lo, 0x1.0p-60);
  r = m::two_sum(0x1.0p53, 1.0);  // 2^53 + 1 rounds to 2^53 (ties to even); error is 1
  CAD_CHECK_EXACT(r.hi, 0x1.0p53);
  CAD_CHECK_EXACT(r.lo, 1.0);
  // 0.1 + 0.2 = 0x1.33333333333338p-2 exactly; it rounds (ties to even) to 0x1.3333333333334p-2,
  // so the error is -2^-55.
  r = m::two_sum(0.1, 0.2);
  CAD_CHECK_EXACT(r.hi, 0x1.3333333333334p-2);
  CAD_CHECK_EXACT(r.lo, -0x1.0p-55);
  r = m::two_sum(3.0, -3.0);
  CAD_CHECK_EXACT(r.hi, 0.0);
  CAD_CHECK_EXACT(r.lo, 0.0);
  r = m::two_sum(5.0, 0.25);  // exact sum: no error
  CAD_CHECK_EXACT(r.hi, 5.25);
  CAD_CHECK_EXACT(r.lo, 0.0);
}

CAD_TEST(two_sum_matches_ordered_fast_two_sum) {
  cad_test::Rng rng(50);
  for (int i = 0; i < 100000; ++i) {
    const double a = random_double(rng, 60);
    const double b = random_double(rng, 60);
    const m::TwoTerm r = m::two_sum(a, b);
    const m::TwoTerm f = std::fabs(a) >= std::fabs(b) ? m::fast_two_sum(a, b) : m::fast_two_sum(b, a);
    CAD_CHECK_EXACT(r.hi, a + b);
    CAD_CHECK_EXACT(r.hi, f.hi);
    CAD_CHECK_EXACT(r.lo, f.lo);
    // The error is at most half an ulp of hi.
    CAD_CHECK(std::fabs(r.lo) <= std::fabs(r.hi) * 0x1.0p-53);
  }
}

CAD_TEST(fast_two_sum_exact_cases) {
  m::TwoTerm r = m::fast_two_sum(0x1.0p53, 1.0);
  CAD_CHECK_EXACT(r.hi, 0x1.0p53);
  CAD_CHECK_EXACT(r.lo, 1.0);
  r = m::fast_two_sum(1.0, -0x1.0p-60);
  CAD_CHECK_EXACT(r.hi, 1.0);
  CAD_CHECK_EXACT(r.lo, -0x1.0p-60);
}

CAD_TEST(split_halves_are_26_bit_and_sum_exactly) {
  cad_test::Rng rng(51);
  for (int i = 0; i < 100000; ++i) {
    const double a = random_double(rng, 200);
    const m::TwoTerm s = m::split(a);
    CAD_CHECK_EXACT(s.hi + s.lo, a);
    // Each half has at most 26 significant bits, so its square is exact: check with fma.
    CAD_CHECK_EXACT(std::fma(s.hi, s.hi, -(s.hi * s.hi)), 0.0);
    CAD_CHECK_EXACT(std::fma(s.lo, s.lo, -(s.lo * s.lo)), 0.0);
  }
}

CAD_TEST(two_product_exact_cases) {
  m::TwoTerm r = m::two_product(1.0 + 0x1.0p-30, 1.0 + 0x1.0p-30);  // 1 + 2^-29 + 2^-60
  CAD_CHECK_EXACT(r.hi, 1.0 + 0x1.0p-29);
  CAD_CHECK_EXACT(r.lo, 0x1.0p-60);
  r = m::two_product(0x1.0p27 + 1.0, 0x1.0p27 + 1.0);  // 2^54 + 2^28 + 1: the 1 is lost
  CAD_CHECK_EXACT(r.hi, 0x1.0p54 + 0x1.0p28);
  CAD_CHECK_EXACT(r.lo, 1.0);
  r = m::two_product(3.0, 0.5);  // exact product: no error
  CAD_CHECK_EXACT(r.hi, 1.5);
  CAD_CHECK_EXACT(r.lo, 0.0);
}

CAD_TEST(two_product_matches_fma_oracle) {
  cad_test::Rng rng(52);
  // Exponents within +-200 keep products and their errors far from overflow and underflow.
  for (int i = 0; i < 100000; ++i) {
    const double a = random_double(rng, 200);
    const double b = random_double(rng, 200);
    const m::TwoTerm r = m::two_product(a, b);
    CAD_CHECK_EXACT(r.hi, a * b);
    CAD_CHECK_EXACT(r.lo, std::fma(a, b, -(a * b)));
  }
}
