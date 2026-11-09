// parallel.hpp — the two parallel loops the kernel uses: parallel_for and ordered parallel_reduce
// (T-013, built on the fixed chunking of cad/core/chunking.hpp and cad/core/thread_pool.hpp).
//
// Both loops split n items into the fixed chunks of chunk_count()/chunk_range() and hand one chunk
// index per task to ThreadPool::run, so the work split never depends on how many threads take part.
// parallel_reduce goes further and combines the per-chunk results strictly in chunk-index order,
// which is what makes a floating-point reduction bit-identical for any worker count — D-004 rules 1
// (fixed partitioning) and 2 (fixed reduction order).
//
// Why the D-004 guarantee holds, in the three facts the implementation actually relies on:
//   * the chunks are a pure function of n and grain (chunking.hpp takes no thread count), so every
//     run of the kernel splits the same items the same way;
//   * chunk k writes only partial[k] — one element of a std::vector of one-member structs, so no two
//     chunks ever share a byte — so which thread computed partial[k], and in what order the chunks
//     finished, cannot change what lands in it. The wrapper matters for a bool T:
//     std::vector<bool> packs its elements into shared words, and two chunks writing neighbouring
//     partials would write the same memory at the same time;
//   * the combination runs on the calling thread alone, in a plain ascending for-loop over k, so the
//     summation order is fixed: init + partial[0] + partial[1] + ... + partial[K-1].
// Floating-point addition is not associative, so the order is the result. Nothing else about a run
// (worker count, which thread won which index, how the pool interleaved the calls) reaches the value.
//
// What the result DOES depend on: the grain. A different grain is a different chunking and therefore
// a different summation order, so it can differ in the last bits from another grain — with the same n
// and grain, two runs give the same 64-bit pattern. Reproducibility means "same n, same grain, same
// answer", not "any grain, same answer"; a kernel-wide result must therefore be reduced with a grain
// that is part of the fixed formula, not one chosen from the machine.
//
// Picking a grain: a chunk is one task, so a chunk must be worth the task overhead (the atomic claim
// plus the call through a FunctionRef). Thousands of cheap items per chunk is a reasonable starting
// point for per-item arithmetic; each thread runs one chunk at a time, so a grain that leaves only
// one or two chunks also leaves most threads idle. A grain of 0 is treated as 1 by chunking.hpp:
// every item its own chunk, which is correct and never divides by zero, but far too fine to be fast.
//
// Rules for the callables:
//   * neither may throw. A task that throws leaves a worker thread, which ends the program;
//     chunk_fn and combine are called inside pool.run (chunk_fn) and on the caller (combine).
//   * chunk_fn may run on any thread and concurrently with other chunks, so it must touch only its
//     own chunk's items and its own local state, and it must be safe to call concurrently, from
//     several threads, on the same object.
//   * body and chunk_fn are called with exactly the chunks of chunk_range(n, grain, k) for
//     k in [0, chunk_count(n, grain)), each one exactly once.
// Thread safety of the loops themselves: as thread-safe as the pool — both only call pool.run, so two
// threads may call them on two different pools, and calls on one pool run one at a time (run_mutex_).
// A nested call on the same pool deadlocks, exactly as a task calling run() would.
//
// Reproducibility (D-004): the only scheduling input is the index pool.run hands out, and each index
// computes only partial[index]. The combine loop is ordinary sequential code.
#pragma once

#include <cstddef>
#include <utility>
#include <vector>

#include "cad/core/chunking.hpp"
#include "cad/core/function_ref.hpp"
#include "cad/core/thread_pool.hpp"

namespace cad::core {

namespace detail {
// One chunk's partial result. Wrapped so std::vector<Partial<bool>> is an ordinary vector:
// std::vector<bool> packs elements into shared words, and chunks would race on them.
template <class T> struct Partial { T value; };
}  // namespace detail

// Runs body once per chunk of a fixed partitioning of [0, n), spread over pool's threads.
//
// In: pool, the pool to run on; n, item count; grain, items per chunk (0 counts as 1); body, called
// as body(Range) with one of the chunks of chunk_range(n, grain, k).
// Implementation: pool.run(chunk_count(n, grain), k -> body(chunk_range(n, grain, k))), so body runs
// exactly once for every k in [0, chunk_count(n, grain)) and returns before parallel_for returns.
// Out: nothing. n == 0 calls body not at all.
// Which thread runs which chunk, and the order of the calls, are unspecified: body must be safe for
// concurrent calls and may only write state that belongs to its own chunk. body must not throw.
// Thread-safe exactly when pool.run is: two calls on one pool never overlap.
inline void parallel_for(ThreadPool& pool, std::size_t n, std::size_t grain,
                         FunctionRef<void(Range)> body) {
  pool.run(chunk_count(n, grain), [&](std::size_t index) { body(chunk_range(n, grain, index)); });
}

// Reduction whose result depends on n and grain only, never on the pool's worker count.
//
// With K = chunk_count(n, grain):
//   1. partial[k].value = chunk_fn(chunk_range(n, grain, k)) for every k, computed in parallel on
//      pool and stored in a std::vector<detail::Partial<T>> of size K whose element k only chunk k
//      ever writes. The one-member wrapper is what keeps that true for a bool T: a plain
//      std::vector<T> would then be the packed std::vector<bool>, whose elements share words, and
//      two chunks writing neighbouring partials would write the same memory at the same time;
//   2. acc = init, then for k = 0, 1, ..., K-1 in that order on the calling thread:
//      acc = combine(std::move(acc), partial[k].value);
//   3. returns acc.
// In: pool, the pool to run on; n, item count; grain, items per chunk (0 counts as 1); init, the
// starting value; chunk_fn, called as chunk_fn(Range) and returning something convertible to T;
// combine, called as combine(T, const T&) and returning something convertible to T.
// Out: the combined value. n == 0 (K == 0) returns init and never calls chunk_fn; combine is then
// called zero times too, so init is never combined with an identity element the caller did not pass.
// T must be default-constructible and move-assignable; the vector holds K value-initialized wrappers
// before step 1 assigns into them, and step 2 move-assigns acc once per chunk.
// Edge cases and costs: allocates one vector of K wrappers per call; chunk_fn runs once per chunk,
// combine exactly K times, left to right, so a non-commutative combine sees chunk order (the
// acceptance test for chunk order relies on this). chunk_fn must not throw and must be safe to call
// concurrently, from several threads, on the same object; combine runs on the calling thread only,
// one call after another, and must not throw.
template <class T, class ChunkFn, class Combine>
T parallel_reduce(ThreadPool& pool, std::size_t n, std::size_t grain, T init, ChunkFn chunk_fn,
                  Combine combine) {
  std::vector<detail::Partial<T>> partial(chunk_count(n, grain));
  pool.run(partial.size(), [&](std::size_t index) {
    partial[index].value = T(chunk_fn(chunk_range(n, grain, index)));
  });
  T acc = std::move(init);
  for (std::size_t k = 0; k < partial.size(); ++k) {
    acc = combine(std::move(acc), partial[k].value);
  }
  return acc;
}

} // namespace cad::core
