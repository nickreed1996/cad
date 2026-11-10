// dense_test.cpp — acceptance tests for T-022: Gaussian elimination with partial pivoting in
// cad/math/dense.hpp.
//
// - exact cases: integer systems whose elimination is exact, so the solution must be exact;
// - pivoting: a zero leading entry (needs a row swap), the tie rule (lower row kept), and the
//   min_pivot test (strict, NaN fails);
// - pinned bits for fixed systems: the operation order is fixed (D-004), so the output bits are; the
//   values were produced by an independent transcription of the task's algorithm;
// - random diagonally dominant systems: residual |A x - b| within an explicit tolerance.
#include "cad/math/dense.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

using cad::math::solve_linear;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

}  // namespace

CAD_TEST(empty_system_succeeds) {
  std::vector<double> a;
  std::vector<double> b;
  CAD_CHECK(solve_linear(a, b, 0, 0.0));
}

CAD_TEST(one_by_one) {
  std::vector<double> a{4.0};
  std::vector<double> b{2.0};
  CAD_CHECK(solve_linear(a, b, 1, 0.0));
  CAD_CHECK_EXACT(b[0], 0.5);
  std::vector<double> z{0.0};
  std::vector<double> zb{1.0};
  CAD_CHECK(!solve_linear(z, zb, 1, 0.0));  // |0| > 0 is false
}

CAD_TEST(exact_integer_system) {
  // Pivots 4 then 4, multipliers 0.5, 0 and 0.25: every operation is exact, so x is exact.
  // [4 2 0; 2 5 1; 0 1 2] x = [8; 11; 0]  ->  x = [1; 2; -1].
  std::vector<double> a{4, 2, 0, 2, 5, 1, 0, 1, 2};
  std::vector<double> b{8, 11, 0};
  CAD_CHECK(solve_linear(a, b, 3, 0.0));
  CAD_CHECK_EXACT(b[0], 1.0);
  CAD_CHECK_EXACT(b[1], 2.0);
  CAD_CHECK_EXACT(b[2], -1.0);
}

CAD_TEST(zero_leading_entry_needs_a_swap) {
  // [0 1; 1 0] x = [3; 5]  ->  x = [5; 3]. Without pivoting this divides by 0.
  std::vector<double> a{0, 1, 1, 0};
  std::vector<double> b{3, 5};
  CAD_CHECK(solve_linear(a, b, 2, 0.0));
  CAD_CHECK_EXACT(b[0], 5.0);
  CAD_CHECK_EXACT(b[1], 3.0);
  // Permutation of 4: rows in reverse order.
  std::vector<double> p{0, 0, 0, 2, 0, 0, 4, 0, 0, 8, 0, 0, 16, 0, 0, 0};
  std::vector<double> pb{2, 4, 8, 16};
  CAD_CHECK(solve_linear(p, pb, 4, 0.0));
  CAD_CHECK_EXACT(pb[0], 1.0);
  CAD_CHECK_EXACT(pb[1], 1.0);
  CAD_CHECK_EXACT(pb[2], 1.0);
  CAD_CHECK_EXACT(pb[3], 1.0);
}

CAD_TEST(partial_pivoting_picks_the_largest) {
  // [1e-20 1; 1 1] x = [1; 2]: pivoting on 1e-20 would give x0 = 0; the largest-magnitude pivot
  // (row 1) gives x0 = 1, x1 = 1 to double precision.
  std::vector<double> a{1e-20, 1, 1, 1};
  std::vector<double> b{1, 2};
  CAD_CHECK(solve_linear(a, b, 2, 0.0));
  CAD_CHECK_EXACT(b[0], 1.0);
  CAD_CHECK_EXACT(b[1], 1.0);
}

CAD_TEST(singular_and_min_pivot) {
  std::vector<double> a{1, 2, 2, 4};  // rank 1: second pivot is exactly 0
  std::vector<double> b{1, 2};
  CAD_CHECK(!solve_linear(a, b, 2, 0.0));
  // The first pivot is 2 (row 1). |2| > 2 is false: the test is strict.
  std::vector<double> c{1, 0, 2, 1};
  std::vector<double> cb{1, 1};
  CAD_CHECK(!solve_linear(c, cb, 2, 2.0));
  std::vector<double> d{1, 0, 2, 1};
  std::vector<double> db{1, 1};
  CAD_CHECK(solve_linear(d, db, 2, 0.49));  // pivots 2 and -0.5 both pass
  // Second pivot: after eliminating with row [2 1], row [1 0] becomes [0 -0.5]: |-0.5| > 0.5 fails.
  std::vector<double> e{1, 0, 2, 1};
  std::vector<double> eb{1, 1};
  CAD_CHECK(!solve_linear(e, eb, 2, 0.5));
  std::vector<double> f{1, 0, 2, 1};
  std::vector<double> fb{1, 1};
  CAD_CHECK(solve_linear(f, fb, 2, 0.25));
  CAD_CHECK_EXACT(fb[0], 1.0);   // x0 = 1, x1 = -1
  CAD_CHECK_EXACT(fb[1], -1.0);
}

CAD_TEST(nan_pivot_fails) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> a{nan, 1, 1, 1};
  std::vector<double> b{1, 1};
  // Column 0 candidates: NaN and 1; fabs(1) > fabs(NaN) is false, so the NaN row stays the pivot
  // and !(NaN > min_pivot) fails it.
  CAD_CHECK(!solve_linear(a, b, 2, 0.0));
}

CAD_TEST(span_sizes_are_checked) {
  std::vector<double> a{1, 0, 0};  // needs 4
  std::vector<double> b{1, 1};
  CAD_CHECK(!solve_linear(a, b, 2, 0.0));
  std::vector<double> a2{1, 0, 0, 1};
  std::vector<double> b2{1};  // needs 2
  CAD_CHECK(!solve_linear(a2, b2, 2, 0.0));
  // Larger spans are fine: only the first n * n and n entries are used.
  std::vector<double> a3{2, 0, 0, 4, 99, 99};
  std::vector<double> b3{2, 8, 77};
  CAD_CHECK(solve_linear(a3, b3, 2, 0.0));
  CAD_CHECK_EXACT(b3[0], 1.0);
  CAD_CHECK_EXACT(b3[1], 2.0);
  CAD_CHECK_EXACT(b3[2], 77.0);
  CAD_CHECK_EXACT(a3[4], 99.0);
}

CAD_TEST(pinned_bits_general_4x4) {
  std::vector<double> a{0.3, 1.7, -2.1, 0.5, 1.1, -0.4, 0.9, 2.2, -1.3, 0.8, 0.6, -0.7, 0.2, 2.5, 1.4, 0.1};
  std::vector<double> b{1.0, 2.0, 3.0, 4.0};
  CAD_CHECK(solve_linear(a, b, 4, 0.0));
  CAD_CHECK_EXACT(b[0], -0x1.1e45b2a7ec009p+1);
  CAD_CHECK_EXACT(b[1], 0x1.4bc36b318d99fp+0);
  CAD_CHECK_EXACT(b[2], 0x1.719ccda1ea710p-1);
  CAD_CHECK_EXACT(b[3], 0x1.f7b7b35b72e29p+0);
}

CAD_TEST(pinned_bits_pivot_tie_keeps_lower_row) {
  // Column 0 has 1 and -1: equal magnitude, so row 0 stays the pivot.
  std::vector<double> a{1.0, 0.1, 0.3, -1.0, 0.7, 0.2, 0.5, 0.3, 0.9};
  std::vector<double> b{0.1, 0.2, 0.3};
  CAD_CHECK(solve_linear(a, b, 3, 0.0));
  CAD_CHECK_EXACT(b[0], 0.0);
  CAD_CHECK_EXACT(b[1], 0x1.af286bca1af2bp-3);
  CAD_CHECK_EXACT(b[2], 0x1.0d79435e50d79p-2);
}

CAD_TEST(random_diagonally_dominant_systems) {
  Lcg rng{2026};
  int bad = 0;
  for (std::size_t n = 2; n <= 24; ++n) {
    for (int rep = 0; rep < 20; ++rep) {
      std::vector<double> a(n * n);
      std::vector<double> x(n);
      for (std::size_t i = 0; i < n; ++i) {
        x[i] = rng.uniform() * 10.0;
        for (std::size_t j = 0; j < n; ++j) {
          a[i * n + j] = rng.uniform();
        }
        a[i * n + i] += static_cast<double>(n) * (a[i * n + i] < 0.0 ? -1.0 : 1.0);
      }
      std::vector<double> b(n, 0.0);
      for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
          b[i] += a[i * n + j] * x[j];
        }
      }
      const std::vector<double> a0 = a;
      const std::vector<double> b0 = b;
      if (!solve_linear(a, b, n, 1e-12)) {
        ++bad;
        continue;
      }
      for (std::size_t i = 0; i < n; ++i) {
        double r = -b0[i];
        for (std::size_t j = 0; j < n; ++j) {
          r += a0[i * n + j] * b[j];
        }
        bad += (std::fabs(r) <= 1e-11) ? 0 : 1;           // residual, explicit tolerance
        bad += (std::fabs(b[i] - x[i]) <= 1e-11) ? 0 : 1;  // well conditioned: close to x
      }
    }
  }
  CAD_CHECK(bad == 0);
}
