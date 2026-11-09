// thread_pool.hpp — cad::core::ThreadPool: a fixed set of worker threads that calls task(i) exactly
// once for every index i in [0, count) and returns only when all of those calls have returned. This
// is the engine of the job system in docs/decisions/D-004; later tasks build parallel_for and
// ordered parallel_reduce on top of it using fixed chunks (cad/core/chunking.hpp).
//
// What one run() guarantees:
//   * task(i) is called exactly once for every i in [0, count), and run() returns only after every
//     call has returned;
//   * with 0 workers the calls are task(0), task(1), ... in order, on the calling thread;
//   * two runs on the same pool never overlap, even when their run() calls come from different
//     threads, because run_mutex_ is held for the whole of run();
//   * everything a task wrote happens-before run() returns, so the caller can read the results.
// What it does not guarantee: which thread runs which index, or the order of the calls whenever more
// than one thread takes part. Results must not depend on either — the tasks that come later give each
// index its own output slot, which is what keeps a run bit-identical for any worker count (D-004).
//
// Rules for task: it must not throw (an exception leaving a worker thread ends the program) and it
// must not call run() on the same pool, because the run_mutex_ such a nested run needs is already
// held and the caller would wait forever. It must be safe to call concurrently from several threads
// and must outlive run(): it reaches the workers as a FunctionRef, which owns nothing
// (cad/core/function_ref.hpp).
//
// How the synchronization works, for a run with at least one worker:
//   run() holds run_mutex_, so exactly one run is in flight. Under state_mutex_ it stores the task
//   and the count, resets next_ to 0, sets pending_ to the number of workers, adds one to
//   generation_ and notifies start_cv_. A worker waits on start_cv_ until generation_ differs from
//   the generation it last saw (or until stop_ is set), so a worker that wakes late cannot miss a
//   run: it joins that run instead. It then claims indices with next_.fetch_add(1) until it gets one
//   that is not below count, takes state_mutex_ back, decrements pending_ and, if that reached 0,
//   notifies done_cv_. The caller claims indices the same way, then waits on done_cv_ until
//   pending_ == 0. Every worker checks in exactly once per run, so pending_ == 0 also means no worker
//   can still be touching the task — that is what makes it safe for run() to return and the caller's
//   callable to die.
//   Only next_ is used outside state_mutex_, and it is an atomic. task_, count_, pending_,
//   generation_ and stop_ are read and written only under state_mutex_, which supplies the
//   release-acquire edges: the state a worker reads was written before the lock it just took was
//   released, and the decrement a worker makes is visible to the caller waiting on done_cv_.
//
// Thread safety: run(), thread_count() and hardware_workers() are safe to call from any thread. The
// constructor and destructor are not: they must not overlap with run() on the same pool.
//
// Reproducibility (D-004): the pool does no floating-point arithmetic at all. The only scheduling
// input is the index an atomic counter hands out, and each index computes only its own output.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

#include "cad/core/function_ref.hpp"

namespace cad::core {

// A fixed set of worker threads plus the calling thread, running one run at a time.
// See the file header for the guarantees, what is left unspecified, and the scheme below.
class ThreadPool {
public:
  // Starts `workers` extra threads and returns once they exist. 0 is allowed: every task then runs
  // on the calling thread. In: workers, how many helper threads to start; no upper bound is imposed
  // beyond what the platform can create. Edge cases: the threads idle until the first run(), so an
  // unused pool costs `workers` stopped threads and nothing else.
  explicit ThreadPool(std::size_t workers);

  // Stops and joins every worker, so the pool is fully finished when it returns. Must not be called
  // while run() is in progress (on any thread): the destructor never waits for a run to end, it only
  // tells the workers to leave and joins them.
  ~ThreadPool();

  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;

  // workers + 1: the workers the constructor started, plus the thread that calls run(). Safe from
  // any thread; the value never changes after construction.
  std::size_t thread_count() const noexcept;

  // Calls task(i) exactly once for every i in [0, count) — on the workers and on the calling thread —
  // and returns only after every call has returned. In: count, number of indices (0 returns at once,
  // having called nothing); task, called with an index below count.
  // With 0 workers the calls are task(0), task(1), ... in order on the calling thread. With workers,
  // which thread runs which index is unspecified, and the calls may overlap.
  // Concurrent calls from several threads are allowed and run one after another (run_mutex_); a task
  // must not call run() on the same pool, and must not throw.
  void run(std::size_t count, FunctionRef<void(std::size_t)> task);

  // A sensible default worker count for ThreadPool's constructor: the thread per CPU the platform
  // reports, minus the calling thread. In: nothing; std::thread::hardware_concurrency() is the only
  // input. Out: that value minus 1, or 0 when it reports 0 (unknown) or 1. Never throws.
  static std::size_t hardware_workers() noexcept;

private:
  // Worker body: waits for a generation it has not seen, claims indices until the count runs out,
  // checks in (decrement pending_, notify done_cv_ if it hit 0), and waits again — until stop_.
  void worker_loop();

  // Calls task(i) for every index this thread manages to claim from next_ for the given count,
  // starting at the first still unclaimed index and going up. Shared by the workers and the caller,
  // which is what makes every index run exactly once in total.
  void claim_indices(std::size_t count, FunctionRef<void(std::size_t)> task);

  std::size_t worker_count_;             // extra threads started at construction; never changes
  std::mutex run_mutex_;                 // held for the whole of run(), so runs never overlap
  std::mutex state_mutex_;               // guards stop_, generation_, pending_, count_ and task_;
                                         // both conditions below are always waited on while holding it
  std::condition_variable start_cv_;     // workers wait here for a new generation, or for stop_
  std::condition_variable done_cv_;      // the caller waits here for pending_ to reach 0
  bool stop_;                            // set by the destructor before it joins the workers
  std::uint64_t generation_;             // counts runs; a worker compares it with the last it saw
  std::size_t pending_;                  // workers that have not checked in for the current run
  std::size_t count_;                    // indices in the current run
  const FunctionRef<void(std::size_t)>* task_; // set by run(); alive for the whole run
  std::atomic<std::size_t> next_;        // next index to claim; run() resets it to 0 before each run
  std::vector<std::thread> threads_;     // the workers; ~ThreadPool joins them all
};

} // namespace cad::core
