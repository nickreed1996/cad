// timing.hpp — a monotonic stopwatch and a deterministic summary of timing samples.
//
// What it is for: the benchmark harness (M1, SPEC §13) times each benchmark with Stopwatch over many
// repetitions and reports the min, max, median and mean of those samples with summarize.
//
// Stopwatch reads std::chrono::steady_clock. That clock is monotonic: it never goes backwards, unlike
// system_clock, which can jump when the clock is set, and an elapsed time must not depend on that.
//
// The median is the headline number. One slow repetition (the OS scheduling something else) moves the
// mean but barely moves the median.
//
// A summary is reproducible (D-004): the same set of samples gives bit-identical results on every
// machine, because the order of the arithmetic is fixed below — the mean's sum runs over the sorted
// samples, so it depends only on the set of values, not on the order they were measured in. The
// timings themselves of course vary from run to run.
//
// summarize sorts its argument in place.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace cad::core {

// Measures elapsed wall time on std::chrono::steady_clock. A Stopwatch is a value holding one time
// point; no sharing is intended.
class Stopwatch {
 public:
  // Starts timing at the current steady_clock time.
  Stopwatch() noexcept : start_(std::chrono::steady_clock::now()) {}

  // Starts timing again from now, discarding the previous start.
  void restart() noexcept { start_ = std::chrono::steady_clock::now(); }

  // Whole nanoseconds since this watch was started or last restarted, truncated toward zero. Never
  // negative and never decreases between two calls, because steady_clock does not go backwards.
  std::int64_t elapsed_ns() const noexcept {
    const auto d = std::chrono::steady_clock::now() - start_;
    return std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();
  }

  // Elapsed time in seconds, exactly static_cast<double>(elapsed_ns()) / 1e9 — not elapsed_ns()
  // multiplied by a reciprocal, which differs in the last bit for many n.
  double elapsed_seconds() const noexcept { return static_cast<double>(elapsed_ns()) / 1e9; }

 private:
  std::chrono::steady_clock::time_point start_;
};

// Summary of a set of timing samples, for example seconds per repetition. All fields are 0.0 when
// there are no samples.
struct SampleSummary {
  std::size_t count = 0;
  double min = 0.0;
  double max = 0.0;
  double median = 0.0;
  double mean = 0.0;
};

// Summarizes samples: sorts them ascending in place with std::sort, then, with n = samples.size() and
// s the sorted samples, sets count = n, min = s[0], max = s[n - 1],
//   median = s[n / 2] if n is odd, else (s[n / 2 - 1] + s[n / 2]) / 2.0,
// and mean from sum = 0.0; for i = 0 .. n - 1 in order: sum = sum + s[i];
//   mean = sum / static_cast<double>(n).
// Returns SampleSummary{} (count 0, every field 0.0) when there are no samples. The argument is left
// sorted. Domain: no NaN in samples (std::sort needs an ordering) and values whose sum does not
// overflow. Cost: one sort.
inline SampleSummary summarize(std::span<double> samples) noexcept {
  std::sort(samples.begin(), samples.end());
  SampleSummary out;
  const std::size_t n = samples.size();
  if (n == 0) return out;
  out.count = n;
  out.min = samples[0];
  out.max = samples[n - 1];
  out.median = (n % 2 == 1) ? samples[n / 2] : (samples[n / 2 - 1] + samples[n / 2]) / 2.0;
  double sum = 0.0;
  for (std::size_t i = 0; i < n; ++i) sum = sum + samples[i];
  out.mean = sum / static_cast<double>(n);
  return out;
}

}  // namespace cad::core
