// thread_pool.cpp — implements cad::core::ThreadPool. See cad/core/thread_pool.hpp for the
// guarantees (every index once, all calls finished on return, runs serialized by run_mutex_), the
// rules for a task, and the generation/pending scheme the code below follows step by step.
#include "cad/core/thread_pool.hpp"

namespace cad::core {

// Starts the worker threads. They go through the constructor's `this`, so they are created last,
// after every member they read is initialized. Initializers are in declaration order.
ThreadPool::ThreadPool(std::size_t workers)
    : worker_count_(workers), stop_(false), generation_(0), pending_(0), count_(0), task_(nullptr),
      next_(0) {
  threads_.reserve(worker_count_);
  for (std::size_t w = 0; w < worker_count_; ++w) {
    threads_.emplace_back([this] { worker_loop(); });
  }
}

// Tells the workers to leave and waits for them. stop_ is set under state_mutex_ so that a worker
// either is already waiting — the notify below wakes it — or has not taken state_mutex_ yet and will
// see stop_ when it does; no worker can miss the message and wait forever.
ThreadPool::~ThreadPool() {
  {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    stop_ = true;
  }
  start_cv_.notify_all();
  for (std::thread& worker : threads_) {
    worker.join();
  }
}

// workers + 1: the threads that may run tasks, the caller included.
std::size_t ThreadPool::thread_count() const noexcept { return worker_count_ + 1; }

// One worker per CPU besides the caller. hardware_concurrency() returns 0 when the count is unknown,
// which is handled by the same branch as a single CPU: nothing to hand out.
std::size_t ThreadPool::hardware_workers() noexcept {
  const unsigned int cpus = std::thread::hardware_concurrency();
  if (cpus <= 1u) {
    return 0;
  }
  return static_cast<std::size_t>(cpus) - 1u;
}

// Publishes one run and helps with it until every index is done.
void ThreadPool::run(std::size_t count, FunctionRef<void(std::size_t)> task) {
  // Held for the whole run, so no other run can start here, and the task/count/next_ state below is
  // only ever written by one thread at a time.
  std::lock_guard<std::mutex> run_lock(run_mutex_);

  // No workers: nothing to publish, nothing to wait for. Sequential and in order, as documented.
  if (worker_count_ == 0) {
    for (std::size_t i = 0; i < count; ++i) {
      task(i);
    }
    return;
  }

  {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    task_ = &task;    // alive until this function returns, which is after every worker checked in
    count_ = count;
    next_.store(0, std::memory_order_relaxed);
    pending_ = worker_count_;  // every worker has one check-in to make for this run
    ++generation_;             // the number the workers compare their own last-seen value with
    start_cv_.notify_all();
  }

  claim_indices(count, task);

  // Wait for the last check-in. pending_ can only reach 0 once every worker has finished claiming,
  // so no worker is touching the task by the time this returns.
  std::unique_lock<std::mutex> state_lock(state_mutex_);
  done_cv_.wait(state_lock, [this] { return pending_ == 0; });
}

// Waits for a run, helps with it, checks in. Repeats until the pool is being destroyed.
void ThreadPool::worker_loop() {
  std::unique_lock<std::mutex> lock(state_mutex_);
  std::uint64_t seen = 0;  // generation this thread last took part in; runs are numbered from 1
  for (;;) {
    // A generation this thread has not seen yet: a run it missed while behind (it never misses one,
    // it only joins late). stop_ is the destructor's way out.
    start_cv_.wait(lock, [this, &seen] { return stop_ || generation_ != seen; });
    if (stop_) {
      return;
    }
    seen = generation_;
    const std::size_t count = count_;
    const FunctionRef<void(std::size_t)> task = *task_;
    lock.unlock();  // the tasks must not hold state_mutex_ while they run

    claim_indices(count, task);

    lock.lock();
    --pending_;
    if (pending_ == 0) {
      done_cv_.notify_one();  // wakes the caller once this was the last worker to finish
    }
  }
}

// Calls task for every index this thread claims from next_ below `count`. Threads that claim past the
// end simply get nothing, which is how the total stays at one call per index.
void ThreadPool::claim_indices(std::size_t count, FunctionRef<void(std::size_t)> task) {
  for (std::size_t i = next_.fetch_add(1, std::memory_order_relaxed); i < count;
       i = next_.fetch_add(1, std::memory_order_relaxed)) {
    task(i);
  }
}

} // namespace cad::core
