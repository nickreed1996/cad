// parallel_test.cpp — acceptance tests for T-013: parallel_for and ordered parallel_reduce in
// cad/core/parallel.hpp.
//
// The point of D-004: a floating-point reduction gives bit-identical results for any number of
// threads, because chunks are fixed (chunking.hpp) and partial results are combined in chunk order.
// These tests compare against a sequential computation with the same chunking, exactly.
#include "cad/core/chunking.hpp"
#include "cad/core/parallel.hpp"
#include "cad/core/thread_pool.hpp"
#include "cad_test.hpp"

#include <atomic>
#include <cmath>
#include <cstddef>
#include <vector>

using cad::core::Range;
using cad::core::ThreadPool;
namespace c = cad::core;

namespace {

double value(std::size_t i) { return std::sin(static_cast<double>(i) * 0.37) * 1e3 + 1e-3 * static_cast<double>(i % 7); }

double chunk_sum(Range r) {
  double s = 0.0;
  for (std::size_t i = r.begin; i < r.end; ++i) s += value(i);
  return s;
}

// The documented result: per-chunk sums left to right, then init + partial[0] + partial[1] + ...
double expected_sum(std::size_t n, std::size_t grain, double init) {
  double acc = init;
  for (std::size_t k = 0; k < c::chunk_count(n, grain); ++k) acc = acc + chunk_sum(c::chunk_range(n, grain, k));
  return acc;
}

}  // namespace

CAD_TEST(parallel_for_visits_every_item_once_in_its_chunk) {
  for (const std::size_t workers : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{7}}) {
    ThreadPool pool(workers);
    for (const std::size_t n : {std::size_t{0}, std::size_t{1}, std::size_t{17}, std::size_t{10000}}) {
      for (const std::size_t grain : {std::size_t{0}, std::size_t{1}, std::size_t{64}, std::size_t{5000}}) {
        std::vector<std::atomic<int>> hits(n);
        std::atomic<int> bad_ranges{0};
        c::parallel_for(pool, n, grain, [&](Range r) {
          // Every range handed out is exactly one of the fixed chunks.
          const std::size_t g = grain == 0 ? 1 : grain;
          if (r.begin % g != 0 || r.size() == 0 || r.size() > g || r.end > n) bad_ranges.fetch_add(1);
          for (std::size_t i = r.begin; i < r.end; ++i) hits[i].fetch_add(1);
        });
        CAD_CHECK(bad_ranges.load() == 0);
        for (const std::atomic<int>& h : hits) CAD_CHECK(h.load() == 1);
      }
    }
  }
}

CAD_TEST(reduce_is_bit_identical_for_any_worker_count) {
  const std::size_t n = 100000;
  for (const std::size_t grain : {std::size_t{1}, std::size_t{100}, std::size_t{4096}}) {
    const double want = expected_sum(n, grain, 0.25);
    for (const std::size_t workers : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{7}}) {
      ThreadPool pool(workers);
      const double got = c::parallel_reduce(pool, n, grain, 0.25, chunk_sum,
                                            [](double a, double b) { return a + b; });
      CAD_CHECK_EXACT(got, want);
    }
  }
}

CAD_TEST(reduce_combines_in_chunk_order) {
  // A non-commutative combine: appending chunk starts must give them in increasing order.
  ThreadPool pool(3);
  const std::size_t n = 1000;
  const std::size_t grain = 7;
  const std::vector<std::size_t> starts = c::parallel_reduce(
      pool, n, grain, std::vector<std::size_t>{},
      [](Range r) { return std::vector<std::size_t>{r.begin}; },
      [](std::vector<std::size_t> acc, const std::vector<std::size_t>& part) {
        acc.insert(acc.end(), part.begin(), part.end());
        return acc;
      });
  CAD_REQUIRE(starts.size() == c::chunk_count(n, grain));
  for (std::size_t k = 0; k < starts.size(); ++k) CAD_CHECK(starts[k] == k * grain);
}

CAD_TEST(reduce_of_nothing_is_init) {
  ThreadPool pool(2);
  int calls = 0;
  const double r = c::parallel_reduce(pool, 0, 10, 42.5, [&calls](Range) { ++calls; return 1.0; },
                                      [](double a, double b) { return a + b; });
  CAD_CHECK_EXACT(r, 42.5);
  CAD_CHECK(calls == 0);
}

CAD_TEST(grain_changes_rounding_but_thread_count_does_not) {
  // Documented: the result depends on n and grain (the chunking) only. Two different grains are
  // allowed to differ in the last bits; with these values they do.
  ThreadPool pool(3);
  const auto add = [](double a, double b) { return a + b; };
  const double g1 = c::parallel_reduce(pool, 100000, 1, 0.0, chunk_sum, add);
  const double g4096 = c::parallel_reduce(pool, 100000, 4096, 0.0, chunk_sum, add);
  CAD_CHECK_EXACT(g1, expected_sum(100000, 1, 0.0));
  CAD_CHECK_EXACT(g4096, expected_sum(100000, 4096, 0.0));
  CAD_CHECK_NEAR(g1, g4096, 1e-6);  // same sum, different rounding order
}

CAD_TEST(reduce_with_bool_partials_is_race_free) {
  // std::vector<bool> packs elements into shared words, so storing bool partials in one would make
  // neighbouring chunks write the same memory. The review runs this under tsan.
  for (const std::size_t workers : {std::size_t{0}, std::size_t{3}, std::size_t{7}}) {
    ThreadPool pool(workers);
    const auto all_even = [](Range r) {
      bool ok = true;
      for (std::size_t i = r.begin; i < r.end; ++i) ok = ok && (2 * i) % 2 == 0;
      return ok;
    };
    const auto both = [](bool a, bool b) { return a && b; };
    CAD_CHECK(c::parallel_reduce(pool, 100000, 1, true, all_even, both));
    const bool any_big = c::parallel_reduce(pool, 100000, 1, false,
                                            [](Range r) { return r.begin == 99999; },
                                            [](bool a, bool b) { return a || b; });
    CAD_CHECK(any_big);
  }
}
