// expansion_test.cpp — acceptance tests for T-007: exact expansion arithmetic in
// cad/math/expansion.hpp.
//
// Oracle: all inputs are integer-valued doubles below 2^60 in magnitude, so every component of every
// result is an integer too (errors of integer sums and products are integers), and the exact value
// of an expansion can be summed in int64 without overflow. Each result must sum exactly to the
// int64 total of its inputs, have no zero components (unless it is the single component 0), and be
// ordered by strictly increasing magnitude. For large magnitudes, scale_expansion is also checked
// against a second oracle built from two_product and expansion_sum.
#include "cad/math/eft.hpp"
#include "cad/math/expansion.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace m = cad::math;

namespace {

// Random integer-valued double with |value| < 2^limit_bits, random bit length and sign.
double random_integer(cad_test::Rng& rng, int limit_bits) {
  const int bits = 1 + static_cast<int>(rng.next_u64() % 53u);
  const int max_shift = limit_bits - bits;
  const int shift = max_shift > 0 ? static_cast<int>(rng.next_u64() % static_cast<unsigned>(max_shift + 1)) : 0;
  const std::uint64_t mant = rng.next_u64() >> (64 - bits);
  double v = std::ldexp(static_cast<double>(mant), shift);
  if (bits + shift > limit_bits) v = std::ldexp(static_cast<double>(mant >> (bits + shift - limit_bits)), shift);
  return (rng.next_u64() & 1u) != 0 ? -v : v;
}

std::int64_t exact_sum(std::span<const double> e) {
  std::int64_t total = 0;
  for (const double c : e) total += static_cast<std::int64_t>(c);
  return total;
}

// Checks the expansion invariants; returns false (after reporting) if any fails.
bool well_formed(std::span<const double> h) {
  if (h.empty()) return false;
  if (h.size() == 1) return true;  // a single component may be zero
  for (std::size_t i = 0; i < h.size(); ++i) {
    if (!(h[i] < 0.0 || h[i] > 0.0)) return false;
    if (i + 1 < h.size() && !(std::fabs(h[i]) < std::fabs(h[i + 1]))) return false;
  }
  return true;
}

// Builds an expansion of `count` random integers by repeated expansion_sum with one-component
// expansions; also returns the exact int64 sum of the inputs.
std::vector<double> random_expansion(cad_test::Rng& rng, int count, int limit_bits, std::int64_t& total) {
  std::vector<double> e{random_integer(rng, limit_bits)};
  total = static_cast<std::int64_t>(e[0]);
  for (int i = 1; i < count; ++i) {
    const std::array<double, 1> one{random_integer(rng, limit_bits)};
    total += static_cast<std::int64_t>(one[0]);
    std::vector<double> h(e.size() + 1);
    const std::size_t n = m::expansion_sum(e, one, h);
    h.resize(n);
    e = h;
  }
  return e;
}

}  // namespace

CAD_TEST(sum_of_two_single_components) {
  const std::array<double, 1> a{1.0};
  const std::array<double, 1> b{0x1.0p60};
  std::array<double, 2> h{};
  const std::size_t n = m::expansion_sum(a, b, h);
  CAD_REQUIRE(n == 2);
  CAD_CHECK_EXACT(h[0], 1.0);
  CAD_CHECK_EXACT(h[1], 0x1.0p60);
}

CAD_TEST(sum_that_cancels_is_single_zero) {
  const std::array<double, 1> a{5.0};
  const std::array<double, 1> b{-5.0};
  std::array<double, 2> h{7.0, 7.0};
  const std::size_t n = m::expansion_sum(a, b, h);
  CAD_REQUIRE(n == 1);
  CAD_CHECK_EXACT(h[0], 0.0);
}

CAD_TEST(sum_with_exact_double_result_is_single_component) {
  const std::array<double, 1> a{3.0};
  const std::array<double, 1> b{4.0};
  std::array<double, 2> h{};
  CAD_REQUIRE(m::expansion_sum(a, b, h) == 1);
  CAD_CHECK_EXACT(h[0], 7.0);
}

CAD_TEST(random_sums_are_exact) {
  cad_test::Rng rng(70);
  for (int t = 0; t < 20000; ++t) {
    std::int64_t te = 0;
    std::int64_t tf = 0;
    const std::vector<double> e = random_expansion(rng, 1 + static_cast<int>(rng.next_u64() % 3u), 60, te);
    const std::vector<double> f = random_expansion(rng, 1 + static_cast<int>(rng.next_u64() % 3u), 60, tf);
    CAD_REQUIRE(well_formed(e));
    CAD_REQUIRE(well_formed(f));
    std::vector<double> h(e.size() + f.size());
    const std::size_t n = m::expansion_sum(e, f, h);
    CAD_REQUIRE(n >= 1 && n <= h.size());
    h.resize(n);
    CAD_CHECK(well_formed(h));
    CAD_CHECK(exact_sum(h) == te + tf);
  }
}

CAD_TEST(scale_exact_cases) {
  const std::array<double, 1> e{0x1.0p27 + 1.0};
  std::array<double, 2> h{};
  // (2^27 + 1)^2 = 2^54 + 2^28 + 1: the 1 does not fit next to 2^54, so it becomes its own component.
  const std::size_t n = m::scale_expansion(e, 0x1.0p27 + 1.0, h);
  CAD_REQUIRE(n == 2);
  CAD_CHECK_EXACT(h[0], 1.0);
  CAD_CHECK_EXACT(h[1], 0x1.0p54 + 0x1.0p28);
  const std::array<double, 1> z{5.0};
  CAD_REQUIRE(m::scale_expansion(z, 0.0, h) == 1);
  CAD_CHECK_EXACT(h[0], 0.0);
}

CAD_TEST(random_scales_are_exact) {
  cad_test::Rng rng(71);
  for (int t = 0; t < 20000; ++t) {
    std::int64_t te = 0;
    // |sum of e| < 3 * 2^29 and |b| < 2^30, so the product stays below 2^61.
    const std::vector<double> e = random_expansion(rng, 1 + static_cast<int>(rng.next_u64() % 3u), 29, te);
    const double b = random_integer(rng, 30);
    std::vector<double> h(2 * e.size());
    const std::size_t n = m::scale_expansion(e, b, h);
    CAD_REQUIRE(n >= 1 && n <= h.size());
    h.resize(n);
    CAD_CHECK(well_formed(h));
    CAD_CHECK(exact_sum(h) == te * static_cast<std::int64_t>(b));
  }
  // Multi-component expansions: sums of values up to 2^58 usually need several components. With
  // |b| <= 7 the product stays below 3 * 2^58 * 7 < 2^63.
  int multi = 0;
  for (int t = 0; t < 20000; ++t) {
    std::int64_t te = 0;
    const std::vector<double> e = random_expansion(rng, 2 + static_cast<int>(rng.next_u64() % 2u), 58, te);
    if (e.size() > 1) ++multi;
    const double b = static_cast<double>(static_cast<int>(rng.next_u64() % 15u) - 7);
    std::vector<double> h(2 * e.size());
    const std::size_t n = m::scale_expansion(e, b, h);
    CAD_REQUIRE(n >= 1 && n <= h.size());
    h.resize(n);
    CAD_CHECK(well_formed(h));
    CAD_CHECK(exact_sum(h) == te * static_cast<std::int64_t>(b));
  }
  CAD_CHECK(multi > 500);  // the multi-component path really was exercised (about 1100 of 20000)
}

CAD_TEST(large_scales_match_sum_of_exact_products) {
  // Oracle for any magnitude: e * b is exactly the sum over i of two_product(e[i], b), each an
  // exact two-component expansion {lo, hi}. Add them with expansion_sum (checked above against
  // int64), then check that h minus that sum is exactly the zero expansion.
  cad_test::Rng rng(72);
  for (int t = 0; t < 20000; ++t) {
    std::int64_t unused = 0;
    const std::vector<double> e = random_expansion(rng, 2 + static_cast<int>(rng.next_u64() % 3u), 60, unused);
    const double b = random_integer(rng, 60);
    std::vector<double> h(2 * e.size());
    const std::size_t n = m::scale_expansion(e, b, h);
    CAD_REQUIRE(n >= 1 && n <= h.size());
    h.resize(n);
    CAD_CHECK(well_formed(h));

    std::vector<double> ref{0.0};
    for (const double c : e) {
      const m::TwoTerm p = m::two_product(c, b);
      std::vector<double> term;
      if (p.lo < 0.0 || p.lo > 0.0) term.push_back(p.lo);
      term.push_back(p.hi);
      std::vector<double> next(ref.size() + term.size());
      next.resize(m::expansion_sum(ref, term, next));
      ref = next;
    }
    for (double& c : h) c = -c;
    std::vector<double> diff(h.size() + ref.size());
    diff.resize(m::expansion_sum(h, ref, diff));
    CAD_REQUIRE(diff.size() == 1);
    CAD_CHECK_EXACT(diff[0], 0.0);
  }
}

CAD_TEST(estimate_sums_from_smallest_to_largest) {
  const std::array<double, 3> e{1.0, 0x1.0p40, 0x1.0p80};
  CAD_CHECK_EXACT(m::estimate(e), (1.0 + 0x1.0p40) + 0x1.0p80);
  const std::array<double, 1> z{0.0};
  CAD_CHECK_EXACT(m::estimate(z), 0.0);
}

CAD_TEST(precondition_failures_return_zero_and_write_nothing) {
  const std::array<double, 2> e{1.0, 0x1.0p60};
  const std::array<double, 1> f{3.0};
  std::array<double, 2> small{9.0, 9.0};
  CAD_CHECK(m::expansion_sum(e, f, small) == 0);   // needs e.size() + f.size() = 3
  CAD_CHECK(m::scale_expansion(e, 3.0, std::span<double>(small.data(), 3 - 2)) == 0);  // needs 4
  CAD_CHECK(m::expansion_sum(std::span<const double>(), f, small) == 0);  // empty input
  CAD_CHECK(m::scale_expansion(std::span<const double>(), 2.0, small) == 0);
  CAD_CHECK_EXACT(small[0], 9.0);
  CAD_CHECK_EXACT(small[1], 9.0);
}
