// cad_test_main.cpp — runner for the project's test harness (see cad_test.hpp).
//
// Runs the registered cases in declaration order, prints one line per case with its time, and
// returns 1 if any case failed, if no case was registered, or if the filter matched nothing.
#include "cad_test.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <string_view>
#include <vector>

namespace cad_test {
namespace {

struct Case {
  std::string_view name;
  std::string_view file;
  int line;
  TestFn fn;
};

// Function-local static: safe to use from other files' static initializers.
std::vector<Case>& registry() {
  static std::vector<Case> cases;
  return cases;
}

int g_case_failures = 0;

int len(std::string_view s) { return static_cast<int>(s.size()); }

}  // namespace

bool register_case(std::string_view name, std::string_view file, int line, TestFn fn) {
  registry().push_back(Case{name, file, line, fn});
  return true;
}

void report_failure(std::string_view file, int line, std::string_view expr, std::string_view detail) {
  ++g_case_failures;
  std::fprintf(stderr, "  %.*s:%d: CHECK FAILED: %.*s%.*s\n", len(file), file.data(), line,
               len(expr), expr.data(), len(detail), detail.data());
}

void report_failure_near(std::string_view file, int line, std::string_view expr_a,
                         std::string_view expr_b, double a, double b, double tol) {
  ++g_case_failures;
  std::fprintf(stderr,
               "  %.*s:%d: CHECK_NEAR FAILED: %.*s = %.17g, %.*s = %.17g, |diff| = %.17g > tol %.17g\n",
               len(file), file.data(), line, len(expr_a), expr_a.data(), a, len(expr_b),
               expr_b.data(), b, std::fabs(a - b), tol);
}

void report_failure_exact(std::string_view file, int line, std::string_view expr_a,
                          std::string_view expr_b, double a, double b) {
  ++g_case_failures;
  std::fprintf(stderr, "  %.*s:%d: CHECK_EXACT FAILED: %.*s = %.17g (%a), %.*s = %.17g (%a)\n",
               len(file), file.data(), line, len(expr_a), expr_a.data(), a, a, len(expr_b),
               expr_b.data(), b, b);
}

}  // namespace cad_test

int main(int argc, char** argv) {
  using namespace cad_test;
  const std::string_view filter = argc > 1 ? std::string_view(argv[1]) : std::string_view();

  if (registry().empty()) {
    std::fprintf(stderr, "no test cases registered\n");
    return 1;
  }

  int ran = 0;
  int failed = 0;
  for (const Case& c : registry()) {
    if (!filter.empty() && c.name.find(filter) == std::string_view::npos) continue;
    ++ran;
    g_case_failures = 0;
    const auto start = std::chrono::steady_clock::now();
    try {
      c.fn();
    } catch (const RequireFailed&) {
      // Already reported.
    } catch (const std::exception& e) {
      report_failure(c.file, c.line, "unexpected exception: ", e.what());
    } catch (...) {
      report_failure(c.file, c.line, "unexpected exception of unknown type", "");
    }
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    const bool ok = g_case_failures == 0;
    if (!ok) ++failed;
    std::printf("%s %.*s (%.3f ms)\n", ok ? "PASS" : "FAIL", len(c.name), c.name.data(), ms);
  }

  if (ran == 0) {
    std::fprintf(stderr, "no test case matched filter '%.*s'\n", len(filter), filter.data());
    return 1;
  }
  std::printf("%d of %d cases passed\n", ran - failed, ran);
  return failed == 0 ? 0 : 1;
}
