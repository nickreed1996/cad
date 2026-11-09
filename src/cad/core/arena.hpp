// arena.hpp — cad::core::Arena, a bump (monotonic) arena for short-lived scratch memory: many small
// temporary buffers taken from one block of storage and dropped all at once by reset().
//
// Why this exists: a kernel step (expansion scratch, intersection candidates, per-chunk results)
// often needs dozens of small buffers that all die together. One new/delete each pays an allocation
// and a deallocation per buffer; here an allocation is a round-up and an add, nothing is freed one by
// one, and the whole step's storage is released in one place.
//
// What it gives up:
//   * no per-allocation free — individual allocations are never returned to the arena;
//   * no destructors — the arena never runs a destructor, so allocate_array only hands out
//     uninitialized storage for trivially destructible types;
//   * memory is held until reset() or until the Arena is destroyed, never before.
//
// Block policy:
//   * blocks are appended; the current block is always blocks_.back(), and an allocation that does
//     not fit there opens a new block; earlier blocks are never revisited until reset();
//   * whatever was left at the end of a full block stays unused;
//   * a request larger than an ordinary block gets a block of exactly its own size;
//   * reset() frees every block except the first and rewinds it, so the next allocation reuses the
//     first block from its start.
//
// Placement depends only on the sequence of calls, never on the addresses the system returns: every
// block starts at a multiple of kArenaMaxAlign and alignment is computed on the offset inside the
// block, so (block, offset) for a given call sequence is the same in every build and every run.
//
// Out of memory: ::operator new throws std::bad_alloc; allocate() is noexcept, so running out of
// memory calls std::terminate. It is not caught (AGENTS.md, D-002).
//
// Threads: an Arena is not thread-safe. Use one per thread, or synchronize outside it.
#pragma once

#include <algorithm> // std::max
#include <cassert>   // assert
#include <cstddef>   // std::byte, std::size_t
#include <exception> // std::terminate
#include <new>       // ::operator new, ::operator delete, std::align_val_t
#include <type_traits>
#include <vector>

namespace cad::core {

// Largest alignment allocate() supports. Every block starts at a multiple of it.
inline constexpr std::size_t kArenaMaxAlign = 64;

// Capacity of an ordinary block when the constructor is given none.
inline constexpr std::size_t kArenaDefaultBlockSize = 64 * 1024;

// Bump arena for short-lived scratch memory: allocate by moving an offset, drop everything with
// reset(). Not thread-safe, not copyable, not movable; individual allocations are never freed.
class Arena {
 public:
  // Creates an empty arena. block_size: capacity of ordinary blocks, in bytes; 0 is treated as 1.
  // Allocates nothing — the first block is opened by the first allocate().
  explicit Arena(std::size_t block_size = kArenaDefaultBlockSize) noexcept
      : block_size_(block_size == 0 ? 1 : block_size) {}

  // Frees every block still held.
  ~Arena() {
    for (const Block& b : blocks_) {
      ::operator delete(b.data, std::align_val_t{kArenaMaxAlign});
    }
  }
  Arena(const Arena&) = delete;
  Arena& operator=(const Arena&) = delete;
  Arena(Arena&&) = delete;
  Arena& operator=(Arena&&) = delete;

  // Returns size bytes of uninitialized storage whose address is a multiple of align: the memory
  // is only valid until the next reset() or destruction of this arena.
  // In: size, bytes requested (0 is allowed and takes nothing); align, a power of two at most
  // kArenaMaxAlign (a precondition, checked with assert).
  // Out: a pointer into the current block, or into a new block appended when there was no room for
  // the aligned request; adds size to bytes_used(), padding is not counted.
  // The pointer is never null. Running out of memory calls std::terminate.
  void* allocate(std::size_t size, std::size_t align) noexcept {
    assert(align != 0 && (align & (align - 1)) == 0 && align <= kArenaMaxAlign);
    if (!blocks_.empty()) {
      const Block& back = blocks_.back();
      // Rounded-up offset, compared against the capacity in a form that cannot overflow.
      const std::size_t start = (offset_ + align - 1) & ~(align - 1);
      if (start <= back.capacity && size <= back.capacity - start) {
        offset_ = start + size;
        used_ += size;
        return back.data + start;
      }
    }
    const std::size_t capacity = std::max(block_size_, size);
    std::byte* data = static_cast<std::byte*>(::operator new(capacity, std::align_val_t{kArenaMaxAlign}));
    blocks_.push_back(Block{data, capacity});
    offset_ = size;
    used_ += size;
    return data;
  }

  // Returns uninitialized storage for n objects of T, as allocate(n * sizeof(T), alignof(T)).
  // In: n, number of objects; T needs alignof(T) <= kArenaMaxAlign and must be trivially
  // destructible (the arena never runs destructors). Both are checked with static_assert.
  // Out: a pointer to the first object; the objects are not constructed. n may be 0, which takes
  // nothing and still returns a valid pointer.
  // A byte count that overflows is treated as out of memory and calls std::terminate.
  template <class T>
  T* allocate_array(std::size_t n) noexcept {
    static_assert(alignof(T) <= kArenaMaxAlign);
    static_assert(std::is_trivially_destructible_v<T>);
    if (n > static_cast<std::size_t>(-1) / sizeof(T)) {
      std::terminate();
    }
    return static_cast<T*>(allocate(n * sizeof(T), alignof(T)));
  }

  // Drops every allocation: frees every block except the first and rewinds it, so the next
  // allocate() starts again at offset 0 of that first block. Does nothing if no block is held.
  void reset() noexcept {
    if (blocks_.empty()) {
      return;
    }
    for (std::size_t i = 1; i < blocks_.size(); ++i) {
      ::operator delete(blocks_[i].data, std::align_val_t{kArenaMaxAlign});
    }
    blocks_.erase(blocks_.begin() + 1, blocks_.end());
    offset_ = 0;
    used_ = 0;
  }

  // Number of blocks held.
  std::size_t block_count() const noexcept { return blocks_.size(); }

  // Sum of the capacities of the blocks held: the bytes reserved, used or not.
  std::size_t bytes_reserved() const noexcept {
    std::size_t total = 0;
    for (const Block& b : blocks_) {
      total += b.capacity;
    }
    return total;
  }

  // Sum of the size arguments of every allocate() since construction or the last reset(); padding
  // and the capacity of the blocks are not counted.
  std::size_t bytes_used() const noexcept { return used_; }

 private:
  struct Block {
    std::byte* data;
    std::size_t capacity;
  };
  std::vector<Block> blocks_;  // blocks_.back() is the current block
  std::size_t offset_ = 0;     // bytes taken in the current block, padding included
  std::size_t used_ = 0;       // bytes_used()
  std::size_t block_size_;     // ordinary block capacity, >= 1
};

}  // namespace cad::core
