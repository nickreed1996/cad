// bench_test.cpp — acceptance tests for T-025: measure and format_bench_row in cad/core/bench.hpp.
//
// measure: exact call counts, the zero cases, and lower bounds on the time per call from a body that
// spins on steady_clock for a known time (exact bounds, no upper bounds, which a loaded machine
// would break). format_bench_row: exact strings.
#include "cad/core/bench.hpp"
#include "cad_test.hpp"

#include <chrono>
#include <cstddef>
#include <limits>
#include <string>

namespace c = cad::core;
using Clock = std::chrono::steady_clock;

namespace {

void spin(std::chrono::microseconds d) {
  const Clock::time_point t0 = Clock::now();
  while (Clock::now() - t0 < d) {
  }
}

}  // namespace

CAD_TEST(header_constant) {
  static_assert(c::kBenchCsvHeader == "name,samples,min_s,median_s,mean_s,max_s");
}

CAD_TEST(body_is_called_samples_times_calls) {
  int calls = 0;
  auto body = [&calls] { ++calls; };
  const c::SampleSummary r = c::measure(body, 7, 13);
  CAD_CHECK(calls == 7 * 13);
  CAD_CHECK(r.count == 7);
  CAD_CHECK(!(r.min < 0.0));
  CAD_CHECK(!(r.min > r.median) && !(r.median > r.max));

  calls = 0;
  CAD_CHECK(c::measure(body, 1, 1).count == 1);
  CAD_CHECK(calls == 1);
}

CAD_TEST(zero_samples_or_calls_do_nothing) {
  int calls = 0;
  auto body = [&calls] { ++calls; };
  const c::SampleSummary a = c::measure(body, 0, 5);
  const c::SampleSummary b = c::measure(body, 5, 0);
  CAD_CHECK(calls == 0);
  CAD_CHECK(a.count == 0);
  CAD_CHECK(b.count == 0);
  CAD_CHECK_EXACT(a.max, 0.0);
  CAD_CHECK_EXACT(b.mean, 0.0);
}

CAD_TEST(time_is_per_call) {
  // Each call spins at least 500 us, so a sample of 2 calls takes at least 1 ms of steady_clock
  // time after its Stopwatch started: elapsed_ns >= 1'000'000, so elapsed_seconds >= 0.001 and the
  // time per call >= 0.001 / 2 = 0.0005 (division by 2 is exact). Dividing by the sample count (8)
  // instead would give about 0.000125 per call.
  auto body = [] { spin(std::chrono::microseconds(500)); };
  const c::SampleSummary r = c::measure(body, 8, 2);
  CAD_CHECK(r.count == 8);
  CAD_CHECK(r.min >= 0.0005);
  CAD_CHECK(r.mean >= 0.0005);
}

CAD_TEST(time_is_divided_by_the_calls) {
  // A no-op body called 1,000,000 times per sample: a few milliseconds per sample, nanoseconds per
  // call. Not dividing by the calls would report the whole sample (milliseconds). The bound, 1e-4 s
  // per call, would need a sample to take 100 s before a correct implementation fails it.
  int calls = 0;
  auto body = [&calls] { ++calls; };
  const c::SampleSummary r = c::measure(body, 3, 1'000'000);
  CAD_CHECK(calls == 3'000'000);
  CAD_CHECK(r.max < 1e-4);
}

CAD_TEST(stopwatch_starts_before_the_calls) {
  // The first call of each sample spins 2 ms and the second does nothing. Per call that is at least
  // 0.002 / 2 = 0.001 only if the Stopwatch was started before the first call of the sample.
  int k = 0;
  auto body = [&k] {
    if (k % 2 == 0) spin(std::chrono::microseconds(2000));
    ++k;
  };
  const c::SampleSummary r = c::measure(body, 5, 2);
  CAD_CHECK(k == 10);
  CAD_CHECK(r.min >= 0.001);
}

CAD_TEST(row_format) {
  const c::SampleSummary s{3, 1e-9, 4e-9, 2e-9, 2.5e-9};  // count, min, max, median, mean
  CAD_CHECK(c::format_bench_row("orient2d", s) == "orient2d,3,1e-09,2e-09,2.5e-09,4e-09");
  const c::SampleSummary z{};
  CAD_CHECK(c::format_bench_row("empty", z) == "empty,0,0,0,0,0");
  const c::SampleSummary t{1000, 0.001, 0.25, 0.1, 1.0 / 3.0};
  CAD_CHECK(c::format_bench_row("x", t) == "x,1000,0.001,0.1,0.3333333333333333,0.25");
  const c::SampleSummary big{12345678901234ULL, 1.5, 1e300, 123456.75, 5e-324};
  CAD_CHECK(c::format_bench_row("big", big) == "big,12345678901234,1.5,123456.75,5e-324,1e+300");
  // Plain std::to_chars picks fixed or scientific, whichever is shorter (fixed on a tie, so 0.001
  // above is "0.001"): 1e5 is "1e+05" (chars_format::general would write "100000"), 0.0001 is
  // "1e-04" (general: "0.0001"), and 100 and 1200 stay fixed.
  const c::SampleSummary h{2, 100.0, 1e5, 1200.0, 0.0001};
  CAD_CHECK(c::format_bench_row("h", h) == "h,2,100,1200,1e-04,1e+05");
}

CAD_TEST(row_name_is_sanitized) {
  const c::SampleSummary s{1, 1.0, 1.0, 1.0, 1.0};
  CAD_CHECK(c::format_bench_row("a,b\"c\nd\re", s) == "a_b_c_d_e,1,1,1,1,1");
  CAD_CHECK(c::format_bench_row("", s) == ",1,1,1,1,1");
  CAD_CHECK(c::format_bench_row("lang/tokenize 10k", s) == "lang/tokenize 10k,1,1,1,1,1");
  const std::string with_nul("a\0b", 3);  // only the four listed characters are replaced
  CAD_CHECK(c::format_bench_row(with_nul, s) == std::string("a\0b,1,1,1,1,1", 13));
}

CAD_TEST(row_doubles_round_trip) {
  // Shortest round-trip text: reading each field back gives the same double.
  const double v = 0.1 + 0.2;  // 0.30000000000000004
  const c::SampleSummary s{2, v, v, v, v};
  CAD_CHECK(c::format_bench_row("r", s) ==
            "r,2,0.30000000000000004,0.30000000000000004,0.30000000000000004,0.30000000000000004");
  const double m = std::numeric_limits<double>::max();
  const c::SampleSummary t{1, m, m, m, m};
  CAD_CHECK(c::format_bench_row("m", t) ==
            "m,1,1.7976931348623157e+308,1.7976931348623157e+308,1.7976931348623157e+308,"
            "1.7976931348623157e+308");
}
