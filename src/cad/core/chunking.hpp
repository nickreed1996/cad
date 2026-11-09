// chunking.hpp — fixed work partitioning: splitting N items into chunks of a fixed grain (T-006).
//
// This is D-004 rule 1 (fixed partitioning) made concrete. The job system (a later task) hands these
// chunks to worker threads and combines per-chunk results in chunk-index order, so a reduction sums
// the same partial results in the same order whether it runs on one thread or sixty-four. Chunk
// boundaries therefore depend on the item count and the grain only: nothing here takes a thread count,
// and calling chunk_count() or chunk_range() twice in a program always gives the same boundaries.
// Chunk index order means ascending `index` from 0, which is the same as ascending `begin`.
//
// Key rules:
//   - Chunks tile [0, n) exactly: every item is in one chunk, chunks never overlap, the first chunks
//     are exactly `grain` long, and only the last one may be short. chunk_count(n, grain) == 0 only
//     when n == 0, so a non-empty item count always yields at least one non-empty chunk.
//   - No overflow, for any input including n == SIZE_MAX (the tests check that). chunk_count() divides
//     instead of computing (n + g - 1) / g, and chunk_range() checks `index` against chunk_count()
//     before multiplying and picks the end with a subtraction rather than testing `begin + g`. These
//     formulas are fixed; keep them when editing.
//   - A grain of 0 is treated as 1, so every item is its own chunk and no call divides by zero.
//   - An index at or past chunk_count() gives the empty range {n, n}, not a wrapped-around range:
//     reading chunks until one comes back empty is a valid loop, and an out-of-range index never hands
//     a caller a range outside [0, n].
//   - Indices and counts are std::size_t items, not bytes; there are no doubles here, so nothing is
//     tolerance-dependent (D-004 rule 4 has no part to play).
//
// All three functions are constexpr and trivially cheap (a division and a compare), so callers can
// fold them at compile time. Thread safety: pure functions over their arguments, no state.

#pragma once

#include <cstddef>

namespace cad::core {

// Half-open item range [begin, end) — the items a chunk owns. Defaulted to the empty range {0, 0}.
// Plain, trivially copyable, standard-layout, so a chunk list can go to SIMD code or across the C API
// unchanged (D-002). The two fields are the caller's to set; chunk_range() only ever returns a range
// with begin <= end <= n.
struct Range {
  std::size_t begin = 0;
  std::size_t end = 0;

  // Number of items in the range: end - begin, so the empty range gives 0. It wraps for a range with
  // begin > end, which chunk_range() never returns.
  constexpr std::size_t size() const noexcept { return end - begin; }
};

// How many chunks n items make at this grain: ceil(n / g), where g is grain, or 1 when grain is 0.
// Returns 0 only for n == 0. Computed as n / g + (n % g != 0 ? 1 : 0) so it cannot overflow for any
// n up to SIZE_MAX — the obvious (n + g - 1) / g would wrap near SIZE_MAX and answer 0 chunks.
constexpr std::size_t chunk_count(std::size_t n, std::size_t grain) noexcept {
  const std::size_t g = (grain == 0) ? 1 : grain;
  return n / g + (n % g != 0 ? 1 : 0);
}

// Chunk `index` of n items at this grain: begin = index * g, end = min(begin + g, n), with g the
// grain or 1 when grain is 0. All chunks but the last are exactly g long.
// index >= chunk_count(n, grain) returns the empty range {n, n}: see the file header for why that is
// the safe answer. Every other index returns a non-empty range inside [0, n].
constexpr Range chunk_range(std::size_t n, std::size_t grain, std::size_t index) noexcept {
  const std::size_t g = (grain == 0) ? 1 : grain;
  if (index >= chunk_count(n, grain)) {
    return {n, n};
  }
  const std::size_t begin = index * g;  // < n, so no overflow
  return {begin, (n - begin < g) ? n : begin + g};
}

}  // namespace cad::core
