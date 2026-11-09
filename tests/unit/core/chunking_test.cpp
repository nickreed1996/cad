// chunking_test.cpp — acceptance tests for T-006: fixed work partitioning in cad/core/chunking.hpp.
//
// D-004 rule 1: chunk boundaries depend only on the item count and the grain, never on the number of
// threads. These tests check the exact boundaries, full coverage without overlap, and edge cases.
#include "cad/core/chunking.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <limits>
#include <type_traits>

namespace c = cad::core;

namespace {

static_assert(std::is_trivially_copyable_v<c::Range>);
static_assert(c::chunk_count(10, 3) == 4);
static_assert(c::chunk_range(10, 3, 3).begin == 9);
static_assert(c::chunk_range(10, 3, 3).end == 10);
static_assert(c::Range{2, 5}.size() == 3);

}  // namespace

CAD_TEST(chunk_count_rounds_up) {
  CAD_CHECK(c::chunk_count(0, 4) == 0);
  CAD_CHECK(c::chunk_count(1, 4) == 1);
  CAD_CHECK(c::chunk_count(4, 4) == 1);
  CAD_CHECK(c::chunk_count(5, 4) == 2);
  CAD_CHECK(c::chunk_count(1000, 1) == 1000);
  CAD_CHECK(c::chunk_count(7, 100) == 1);
}

CAD_TEST(grain_zero_is_treated_as_one) {
  CAD_CHECK(c::chunk_count(5, 0) == 5);
  const c::Range r = c::chunk_range(5, 0, 2);
  CAD_CHECK(r.begin == 2);
  CAD_CHECK(r.end == 3);
}

CAD_TEST(chunk_ranges_have_exact_boundaries) {
  const c::Range r0 = c::chunk_range(10, 4, 0);
  const c::Range r1 = c::chunk_range(10, 4, 1);
  const c::Range r2 = c::chunk_range(10, 4, 2);
  CAD_CHECK(r0.begin == 0 && r0.end == 4);
  CAD_CHECK(r1.begin == 4 && r1.end == 8);
  CAD_CHECK(r2.begin == 8 && r2.end == 10);  // last chunk is short
  CAD_CHECK(r2.size() == 2);
}

CAD_TEST(chunks_cover_every_item_once_in_order) {
  cad_test::Rng rng(60);
  for (int t = 0; t < 2000; ++t) {
    const std::size_t n = static_cast<std::size_t>(rng.next_u64() % 5000);
    const std::size_t grain = 1 + static_cast<std::size_t>(rng.next_u64() % 300);
    const std::size_t count = c::chunk_count(n, grain);
    std::size_t expected_begin = 0;
    for (std::size_t i = 0; i < count; ++i) {
      const c::Range r = c::chunk_range(n, grain, i);
      CAD_REQUIRE(r.begin == expected_begin);
      CAD_REQUIRE(r.end > r.begin);
      CAD_REQUIRE(r.size() <= grain);
      if (i + 1 < count) CAD_REQUIRE(r.size() == grain);  // only the last chunk may be short
      expected_begin = r.end;
    }
    CAD_CHECK(expected_begin == n);
  }
}

CAD_TEST(out_of_range_index_gives_empty_range_at_end) {
  const c::Range r = c::chunk_range(10, 4, 3);
  CAD_CHECK(r.begin == 10);
  CAD_CHECK(r.end == 10);
  CAD_CHECK(r.size() == 0);
  const c::Range far = c::chunk_range(10, 4, 1000);
  CAD_CHECK(far.begin == 10 && far.end == 10);
}

CAD_TEST(huge_counts_do_not_overflow) {
  const std::size_t max = std::numeric_limits<std::size_t>::max();
  CAD_CHECK(c::chunk_count(max, 1) == max);
  CAD_CHECK(c::chunk_count(max, 2) == max / 2 + 1);
  const std::size_t grain = std::size_t{1} << 40;
  const std::size_t last = c::chunk_count(max, grain) - 1;
  const c::Range r = c::chunk_range(max, grain, last);
  CAD_CHECK(r.end == max);
  CAD_CHECK(r.begin == last * grain);
  const c::Range past = c::chunk_range(max, grain, last + 1);
  CAD_CHECK(past.begin == max && past.end == max);
}
