// thread_pool_test.cpp — acceptance tests for T-010: cad::core::ThreadPool.
//
// Checks that run() calls every index exactly once, that results written per index are identical
// for any worker count (D-004), that all threads really run at the same time, that back-to-back and
// concurrent run() calls are safe, and that pools start and stop cleanly. Run under the tsan preset
// in review.
#include "cad/core/function_ref.hpp"
#include "cad/core/thread_pool.hpp"
#include "cad_test.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <thread>
#include <vector>

using cad::core::ThreadPool;

namespace {

// Work whose result depends only on the index.
double work(std::size_t i) {
  double x = static_cast<double>(i) * 0.001;
  for (int k = 0; k < 50; ++k) x = std::sin(x) + 0.5 * x;
  return x;
}

bool every_index_once(ThreadPool& pool, std::size_t count) {
  std::vector<std::atomic<int>> hits(count);
  pool.run(count, [&hits](std::size_t i) { hits[i].fetch_add(1, std::memory_order_relaxed); });
  for (const std::atomic<int>& h : hits) {
    if (h.load() != 1) return false;
  }
  return true;
}

}  // namespace

CAD_TEST(thread_count_counts_the_caller) {
  ThreadPool none(0);
  ThreadPool three(3);
  CAD_CHECK(none.thread_count() == 1);
  CAD_CHECK(three.thread_count() == 4);
  CAD_CHECK(ThreadPool::hardware_workers() + 1 >= 1);
}

CAD_TEST(every_index_runs_exactly_once) {
  for (const std::size_t workers : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{7}}) {
    ThreadPool pool(workers);
    for (const std::size_t count : {std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{5},
                                    std::size_t{8}, std::size_t{1000}, std::size_t{100000}}) {
      CAD_CHECK(every_index_once(pool, count));
    }
  }
}

CAD_TEST(zero_workers_runs_in_index_order_on_the_caller) {
  ThreadPool pool(0);
  std::vector<std::size_t> order;
  const std::thread::id caller = std::this_thread::get_id();
  bool same_thread = true;
  pool.run(10, [&](std::size_t i) {
    order.push_back(i);
    if (std::this_thread::get_id() != caller) same_thread = false;
  });
  CAD_REQUIRE(order.size() == 10);
  for (std::size_t i = 0; i < 10; ++i) CAD_CHECK(order[i] == i);
  CAD_CHECK(same_thread);
}

CAD_TEST(results_are_identical_for_any_worker_count) {
  const std::size_t n = 20000;
  std::vector<double> reference(n);
  for (std::size_t i = 0; i < n; ++i) reference[i] = work(i);
  for (const std::size_t workers : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{7}}) {
    ThreadPool pool(workers);
    std::vector<double> out(n, -1.0);
    pool.run(n, [&out](std::size_t i) { out[i] = work(i); });
    for (std::size_t i = 0; i < n; ++i) CAD_CHECK_EXACT(out[i], reference[i]);
  }
}

CAD_TEST(all_threads_run_concurrently) {
  // thread_count() tasks that each wait until all of them have started. A thread that is waiting
  // cannot pick up another index, so this finishes only if every thread (workers and caller) runs
  // one task at the same time. The timeout turns a hang into a failure.
  for (const std::size_t workers : {std::size_t{1}, std::size_t{3}, std::size_t{7}}) {
    ThreadPool pool(workers);
    const std::size_t n = pool.thread_count();
    std::atomic<std::size_t> started{0};
    std::atomic<bool> timed_out{false};
    pool.run(n, [&](std::size_t) {
      started.fetch_add(1);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (started.load() < n) {
        if (std::chrono::steady_clock::now() > deadline) {
          timed_out.store(true);
          return;
        }
        std::this_thread::yield();
      }
    });
    CAD_CHECK(!timed_out.load());
    CAD_CHECK(started.load() == n);
  }
}

CAD_TEST(many_back_to_back_runs) {
  ThreadPool pool(3);
  std::atomic<std::uint64_t> total{0};
  for (int r = 0; r < 2000; ++r) {
    pool.run(static_cast<std::size_t>(r % 7), [&total](std::size_t i) { total.fetch_add(i + 1); });
  }
  // Sum over r of (1 + 2 + ... + (r % 7)).
  std::uint64_t expected = 0;
  for (int r = 0; r < 2000; ++r) {
    const std::uint64_t k = static_cast<std::uint64_t>(r % 7);
    expected += k * (k + 1) / 2;
  }
  CAD_CHECK(total.load() == expected);
}

CAD_TEST(run_called_from_several_threads_is_serialized_and_complete) {
  ThreadPool pool(3);
  std::atomic<std::uint64_t> total{0};
  std::vector<std::thread> callers;
  for (int t = 0; t < 4; ++t) {
    callers.emplace_back([&pool, &total]() {
      for (int r = 0; r < 200; ++r) pool.run(50, [&total](std::size_t) { total.fetch_add(1); });
    });
  }
  for (std::thread& c : callers) c.join();
  CAD_CHECK(total.load() == 4u * 200u * 50u);
}

CAD_TEST(pools_start_and_stop_cleanly) {
  for (int i = 0; i < 50; ++i) {
    ThreadPool idle(3);  // destroyed without ever running
  }
  for (int i = 0; i < 50; ++i) {
    ThreadPool used(2);
    CAD_CHECK(every_index_once(used, 100));
  }
}
