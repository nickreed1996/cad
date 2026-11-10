// bench.hpp — the measuring core of the benchmark harness (M1, SPEC §13 "benchmark baselines
// recorded"): measure times a piece of code, format_bench_row writes one result as a CSV row.
//
// Why several calls per sample: one call of a fast function is shorter than the clock can resolve,
// so each sample times `calls_per_sample` calls and divides. A sample's time is therefore the
// elapsed seconds of those calls divided by their number, which includes the loop and the
// FunctionRef call overhead along with the work being measured.
//
// A stopwatch is started before the first call of each sample and read after the last, so every
// sample covers exactly its own calls (cad/core/timing.hpp).
//
// Baselines are stored as CSV rows: plain text that diffs well and that any tool can read. A row is
// name, count, min, median, mean and max separated by ',' with no newline; kBenchCsvHeader is the
// matching header line. Only the characters that would break the row structure (',' '"' '\n' '\r')
// are replaced in the name, and the numbers use std::to_chars, the shortest text that reads back to
// the same double, so a row is fixed by its values (docs/decisions/D-004).
//
// Nothing here promises timing accuracy: the numbers are what std::chrono::steady_clock reported on
// the machine the benchmark ran on.
#pragma once

#include <cassert>
#include <charconv>
#include <cstddef>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "cad/core/function_ref.hpp"
#include "cad/core/timing.hpp"

namespace cad::core {

// The CSV header line matching format_bench_row (no newline).
inline constexpr std::string_view kBenchCsvHeader = "name,samples,min_s,median_s,mean_s,max_s";

// Times `body` and summarizes the seconds per call.
//
// In: body, the code to time; samples, how many samples to take; calls_per_sample, how many times
// body is called inside each sample. body is called exactly samples * calls_per_sample times.
// Out: SampleSummary of the samples, where a sample is elapsed_seconds() of a Stopwatch started
// before the calls divided by calls_per_sample; SampleSummary{} when samples or calls_per_sample
// is 0, without calling body. An exception from body or from the allocation propagates.
inline SampleSummary measure(FunctionRef<void()> body, std::size_t samples,
                             std::size_t calls_per_sample) {
  if (samples == 0 || calls_per_sample == 0) return SampleSummary{};
  std::vector<double> times;
  times.reserve(samples);
  for (std::size_t i = 0; i < samples; ++i) {
    Stopwatch sw;
    for (std::size_t j = 0; j < calls_per_sample; ++j) body();
    times.push_back(sw.elapsed_seconds() / static_cast<double>(calls_per_sample));
  }
  return summarize(times);
}

// Formats one result as a CSV row (no newline): name, count, min, median, mean, max, ','-separated.
//
// In: name, the benchmark's name; each ',', '"', '\n' and '\r' in it is replaced by '_' so a row
// always has six fields, and every other character including an embedded '\0' is copied as it is.
// s, the summary to report.
// Out: the row, with count written by std::to_chars(first, last, s.count) and each double by
// std::to_chars(first, last, value), the shortest text that reads back to the same double, e.g.
// "orient2d,3,1e-09,2e-09,2.5e-09,4e-09" for SampleSummary{3, 1e-9, 4e-9, 2e-9, 2.5e-9}.
inline std::string format_bench_row(std::string_view name, const SampleSummary& s) {
  // 64 bytes holds any std::to_chars result (a double needs at most 24 characters), so an error
  // here would be a bug rather than a value to handle.
  char buf[64];
  std::string out;
  for (const char c : name) {
    out.push_back((c == ',' || c == '"' || c == '\n' || c == '\r') ? '_' : c);
  }
  out.push_back(',');
  {
    const std::to_chars_result res = std::to_chars(buf, buf + sizeof(buf), s.count);
    assert(res.ec == std::errc());
    out.append(buf, static_cast<std::size_t>(res.ptr - buf));
  }
  const double fields[4] = {s.min, s.median, s.mean, s.max};
  for (const double v : fields) {
    out.push_back(',');
    const std::to_chars_result res = std::to_chars(buf, buf + sizeof(buf), v);
    assert(res.ec == std::errc());
    out.append(buf, static_cast<std::size_t>(res.ptr - buf));
  }
  return out;
}

}  // namespace cad::core
