// cad_test.hpp — the project's own test harness. No third-party test framework (D-001, D-005).
//
// Usage:
//   #include "cad_test.hpp"
//   CAD_TEST(vec3_addition) {
//     CAD_CHECK_NEAR(length(v), 13.0, 1e-12);
//   }
//
// Each test file is linked into its own executable together with cad_test_main.cpp. That runner
// executes every registered case in declaration order, prints one PASS/FAIL line per case, and exits
// non-zero if any case fails or if no case ran. Pass a substring as the first argument to run only
// the cases whose names contain it.
//
// Checks:
//   CAD_CHECK(expr)             records a failure and continues the case.
//   CAD_REQUIRE(expr)           records a failure and stops the case.
//   CAD_CHECK_NEAR(a, b, tol)   |a - b| <= tol, for doubles. NaN always fails. Give the reason for
//                               the tolerance in a comment next to the check.
//   CAD_CHECK_EXACT(a, b)       a and b are the same 64-bit pattern. Use it where reproducibility is
//                               the point (D-004). Note that -0.0 and +0.0 differ.
//
// Random inputs: use cad_test::Rng with a fixed seed, so every run sees the same values.
#pragma once

#include <bit>
#include <cmath>
#include <cstdint>
#include <string_view>

namespace cad_test {

// A test case body.
using TestFn = void (*)();

// Registers a case. Called by CAD_TEST during static initialization; returns true so the result can
// initialize a variable.
bool register_case(std::string_view name, std::string_view file, int line, TestFn fn);

// Records a failed CAD_CHECK or CAD_REQUIRE in the running case and prints file:line and the text.
void report_failure(std::string_view file, int line, std::string_view expr, std::string_view detail);

// Records a failed CAD_CHECK_NEAR, printing both values with full precision.
void report_failure_near(std::string_view file, int line, std::string_view expr_a,
                         std::string_view expr_b, double a, double b, double tol);

// Records a failed CAD_CHECK_EXACT, printing both values in decimal and hexadecimal float form.
void report_failure_exact(std::string_view file, int line, std::string_view expr_a,
                          std::string_view expr_b, double a, double b);

// Thrown by CAD_REQUIRE to stop the running case. The runner catches it.
struct RequireFailed {};

// Deterministic pseudo-random numbers (SplitMix64). Same seed, same sequence, on every platform.
class Rng {
public:
  explicit constexpr Rng(std::uint64_t seed) noexcept : state_(seed) {}

  // Next 64 random bits.
  constexpr std::uint64_t next_u64() noexcept {
    state_ += 0x9E3779B97F4A7C15ull;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }

  // Uniform double in [lo, hi), using the top 53 bits.
  constexpr double uniform(double lo, double hi) noexcept {
    const double unit = static_cast<double>(next_u64() >> 11) * 0x1.0p-53;
    return lo + (hi - lo) * unit;
  }

private:
  std::uint64_t state_;
};

}  // namespace cad_test

#define CAD_TEST(name)                                                                            \
  static void cad_test_fn_##name();                                                               \
  [[maybe_unused]] static const bool cad_test_reg_##name =                                        \
      ::cad_test::register_case(#name, __FILE__, __LINE__, &cad_test_fn_##name);                  \
  static void cad_test_fn_##name()

#define CAD_CHECK(expr)                                                                           \
  do {                                                                                            \
    if (!(expr)) ::cad_test::report_failure(__FILE__, __LINE__, #expr, "");                       \
  } while (false)

#define CAD_REQUIRE(expr)                                                                         \
  do {                                                                                            \
    if (!(expr)) {                                                                                \
      ::cad_test::report_failure(__FILE__, __LINE__, #expr, " (required; case stopped)");         \
      throw ::cad_test::RequireFailed{};                                                          \
    }                                                                                             \
  } while (false)

#define CAD_CHECK_NEAR(a, b, tol)                                                                 \
  do {                                                                                            \
    const double cad_a_ = (a);                                                                    \
    const double cad_b_ = (b);                                                                    \
    const double cad_tol_ = (tol);                                                                \
    if (!(std::fabs(cad_a_ - cad_b_) <= cad_tol_))                                                \
      ::cad_test::report_failure_near(__FILE__, __LINE__, #a, #b, cad_a_, cad_b_, cad_tol_);      \
  } while (false)

#define CAD_CHECK_EXACT(a, b)                                                                     \
  do {                                                                                            \
    const double cad_a_ = (a);                                                                    \
    const double cad_b_ = (b);                                                                    \
    if (std::bit_cast<std::uint64_t>(cad_a_) != std::bit_cast<std::uint64_t>(cad_b_))             \
      ::cad_test::report_failure_exact(__FILE__, __LINE__, #a, #b, cad_a_, cad_b_);               \
  } while (false)
