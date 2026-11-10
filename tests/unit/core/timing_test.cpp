// timing_test.cpp — acceptance tests for T-024: Stopwatch and summarize in cad/core/timing.hpp.
//
// Stopwatch readings vary, so its checks bracket each reading between two steady_clock::now() calls
// made by the test (exact bounds, no sleeps, no timing tolerance). summarize is deterministic, so
// its checks compare exact values, including cases that pin the order of the mean's sum.
#include "cad/core/timing.hpp"
#include "cad_test.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace c = cad::core;
using Clock = std::chrono::steady_clock;

namespace {

std::int64_t ns_between(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count();
}

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [0, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-53;
  }
};

}  // namespace

static_assert(noexcept(c::Stopwatch{}));
static_assert(noexcept(c::Stopwatch{}.restart()));
static_assert(noexcept(c::Stopwatch{}.elapsed_ns()));
static_assert(noexcept(c::Stopwatch{}.elapsed_seconds()));

CAD_TEST(construction_starts_the_watch) {
  // start is taken after `before`, and the reading's now() is taken before `after`.
  for (int i = 0; i < 100; ++i) {
    const Clock::time_point before = Clock::now();
    const c::Stopwatch sw;
    const std::int64_t x = sw.elapsed_ns();
    const Clock::time_point after = Clock::now();
    CAD_CHECK(x >= 0);
    CAD_CHECK(x <= ns_between(before, after));
  }
}

CAD_TEST(restart_resets_the_start) {
  c::Stopwatch sw;
  const Clock::time_point t0 = Clock::now();
  while (Clock::now() - t0 < std::chrono::milliseconds(5)) {
  }
  CAD_CHECK(sw.elapsed_ns() >= 5'000'000);  // started before t0
  for (int i = 0; i < 100; ++i) {
    const Clock::time_point before = Clock::now();
    sw.restart();
    const std::int64_t x = sw.elapsed_ns();
    const Clock::time_point after = Clock::now();
    CAD_CHECK(x >= 0);
    CAD_CHECK(x <= ns_between(before, after));
  }
}

CAD_TEST(elapsed_counts_real_time) {
  const c::Stopwatch sw;
  const Clock::time_point t0 = Clock::now();
  while (Clock::now() - t0 < std::chrono::milliseconds(20)) {
  }
  const Clock::time_point t1 = Clock::now();
  const std::int64_t x = sw.elapsed_ns();
  CAD_CHECK(x >= ns_between(t0, t1));  // the watch started before t0 and was read after t1
  CAD_CHECK(x >= 20'000'000);
}

CAD_TEST(readings_never_decrease) {
  const c::Stopwatch sw;
  std::int64_t prev = sw.elapsed_ns();
  bool ok = true;
  for (int i = 0; i < 10000; ++i) {
    const std::int64_t x = sw.elapsed_ns();
    ok = ok && x >= prev;
    prev = x;
  }
  CAD_CHECK(ok);
}

CAD_TEST(seconds_are_nanoseconds_divided_by_1e9) {
  const c::Stopwatch sw;
  const Clock::time_point t0 = Clock::now();
  while (Clock::now() - t0 < std::chrono::milliseconds(3)) {
  }
  bool exact = true;
  for (int i = 0; i < 1000; ++i) {
    const std::int64_t a = sw.elapsed_ns();
    const double s = sw.elapsed_seconds();
    const std::int64_t b = sw.elapsed_ns();
    // s = double(n) / 1e9 for some a <= n <= b, and division by 1e9 is monotone.
    CAD_CHECK(s >= static_cast<double>(a) / 1e9);
    CAD_CHECK(s <= static_cast<double>(b) / 1e9);
    // Exactly that formula: some n in [a, b] gives these bits. (Near 1e-3 s, doubles are about
    // 2e-19 apart and consecutive n about 1e-9 apart, so only n itself can match; n * 1e-9 differs
    // from n / 1e9 in the last bit for many n.)
    // A window wider than 1 ms (the test was descheduled between the reads) is not searched.
    bool found = (b - a > 1'000'000);
    for (std::int64_t n = a; n <= b && !found; ++n) {
      const double want = static_cast<double>(n) / 1e9;
      found = !(s < want) && !(s > want);
    }
    exact = exact && found;
  }
  CAD_CHECK(exact);
}

CAD_TEST(summary_of_nothing) {
  std::vector<double> v;
  const c::SampleSummary r = c::summarize(v);
  CAD_CHECK(r.count == 0);
  CAD_CHECK_EXACT(r.min, 0.0);
  CAD_CHECK_EXACT(r.max, 0.0);
  CAD_CHECK_EXACT(r.median, 0.0);
  CAD_CHECK_EXACT(r.mean, 0.0);
  static_assert(noexcept(c::summarize(v)));
}

CAD_TEST(summary_of_one) {
  std::vector<double> v{2.5};
  const c::SampleSummary r = c::summarize(v);
  CAD_CHECK(r.count == 1);
  CAD_CHECK_EXACT(r.min, 2.5);
  CAD_CHECK_EXACT(r.max, 2.5);
  CAD_CHECK_EXACT(r.median, 2.5);
  CAD_CHECK_EXACT(r.mean, 2.5);
}

CAD_TEST(odd_count_takes_the_middle) {
  std::vector<double> v{3.0, 1.0, 2.0};
  const c::SampleSummary r = c::summarize(v);
  CAD_CHECK(r.count == 3);
  CAD_CHECK_EXACT(r.min, 1.0);
  CAD_CHECK_EXACT(r.max, 3.0);
  CAD_CHECK_EXACT(r.median, 2.0);
  CAD_CHECK_EXACT(r.mean, 2.0);
  // Sorted in place.
  CAD_CHECK_EXACT(v[0], 1.0);
  CAD_CHECK_EXACT(v[1], 2.0);
  CAD_CHECK_EXACT(v[2], 3.0);

  std::vector<double> w{9.0, 100.0, 1.0, 5.0, 7.0};  // sorted 1 5 7 9 100: one outlier
  const c::SampleSummary q = c::summarize(w);
  CAD_CHECK_EXACT(q.median, 7.0);
  CAD_CHECK_EXACT(q.mean, 24.4);  // 122 / 5
  CAD_CHECK_EXACT(q.min, 1.0);
  CAD_CHECK_EXACT(q.max, 100.0);
}

CAD_TEST(even_count_averages_the_two_middle) {
  std::vector<double> v{4.0, 1.0, 3.0, 2.0};
  const c::SampleSummary r = c::summarize(v);
  CAD_CHECK(r.count == 4);
  CAD_CHECK_EXACT(r.median, 2.5);
  CAD_CHECK_EXACT(r.mean, 2.5);
  CAD_CHECK_EXACT(r.min, 1.0);
  CAD_CHECK_EXACT(r.max, 4.0);
  std::vector<double> w{10.0, 0.0};
  CAD_CHECK_EXACT(c::summarize(w).median, 5.0);
  std::vector<double> u{1.0, 2.0, 6.0, 7.0, 8.0, 100.0};  // middle pair 6 and 7
  CAD_CHECK_EXACT(c::summarize(u).median, 6.5);
}

CAD_TEST(mean_sums_the_sorted_samples_in_order) {
  // Sorted: -1e16, 1, 1, 1e16. Left to right: -1e16 + 1 rounds back to -1e16 (the spacing there is
  // 2, and the tie goes to the even neighbour), twice, then + 1e16 gives 0. Summing in input order
  // instead gives 1e16 + 1 = 1e16, - 1e16 = 0, + 1 = 1, so mean 0.25.
  std::vector<double> v{1e16, 1.0, -1e16, 1.0};
  const c::SampleSummary r = c::summarize(v);
  CAD_CHECK_EXACT(r.mean, 0.0);
  CAD_CHECK_EXACT(r.median, 1.0);
  CAD_CHECK_EXACT(r.min, -1e16);
  CAD_CHECK_EXACT(r.max, 1e16);
}

CAD_TEST(mean_divides_by_the_count) {
  // Sorted sum 0.1 + 0.2 + 1.1 = 1.4000000000000001; / 3 gives ...dddf, while * (1.0 / 3) gives
  // 0.4666666666666667 (one ulp lower).
  std::vector<double> v{1.1, 0.1, 0.2};
  CAD_CHECK_EXACT(c::summarize(v).mean, 0x1.ddddddddddddfp-2);
}

CAD_TEST(random_samples_match_a_model) {
  Lcg rng{24};
  for (std::size_t n = 1; n <= 300; n += 7) {
    std::vector<double> v(n);
    for (double& x : v) x = rng.uniform() * 1e-3;
    std::vector<double> s = v;
    // Independent insertion sort.
    for (std::size_t i = 1; i < s.size(); ++i) {
      const double key = s[i];
      std::size_t j = i;
      while (j > 0 && s[j - 1] > key) {
        s[j] = s[j - 1];
        --j;
      }
      s[j] = key;
    }
    double sum = 0.0;
    for (const double x : s) sum = sum + x;
    const double mean = sum / static_cast<double>(n);
    const double median = (n % 2 == 1) ? s[n / 2] : (s[n / 2 - 1] + s[n / 2]) / 2.0;
    const c::SampleSummary r = c::summarize(v);
    CAD_CHECK(r.count == n);
    CAD_CHECK_EXACT(r.min, s.front());
    CAD_CHECK_EXACT(r.max, s.back());
    CAD_CHECK_EXACT(r.median, median);
    CAD_CHECK_EXACT(r.mean, mean);
    bool same = true;
    for (std::size_t i = 0; i < n; ++i) same = same && !(v[i] < s[i]) && !(v[i] > s[i]);
    CAD_CHECK(same);  // the argument is left sorted
  }
}
