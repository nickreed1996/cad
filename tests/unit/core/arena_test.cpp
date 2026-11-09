// arena_test.cpp — acceptance tests for T-019: the bump arena in cad/core/arena.hpp.
//
// Blocks start at multiples of kArenaMaxAlign and alignment is done on offsets, so the position of
// every allocation inside its block is fixed by the call sequence. The tests check those positions
// exactly (as pointer differences), the block policy through block_count/bytes_reserved, and, by
// filling every allocation with its own byte, that no two allocations overlap and none runs past
// its block (AddressSanitizer reports that in the asan preset).
#include "cad/core/arena.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

using cad::core::Arena;
using cad::core::kArenaDefaultBlockSize;
using cad::core::kArenaMaxAlign;

namespace {

static_assert(kArenaMaxAlign == 64);
static_assert(kArenaDefaultBlockSize == 65536);
static_assert(!std::is_copy_constructible_v<Arena>);
static_assert(!std::is_move_constructible_v<Arena>);
static_assert(!std::is_copy_assignable_v<Arena>);
static_assert(!std::is_move_assignable_v<Arena>);
static_assert(noexcept(std::declval<Arena&>().allocate(1, 1)));
static_assert(noexcept(std::declval<Arena&>().reset()));

std::uintptr_t addr(const void* p) { return reinterpret_cast<std::uintptr_t>(p); }

// Distance in bytes from a to b (b at or after a).
std::uintptr_t gap(const void* a, const void* b) { return addr(b) - addr(a); }

// Small deterministic generator (the test must not depend on <random> implementation details).
struct Lcg {
  std::uint64_t s;
  std::uint64_t next() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return s >> 33;
  }
};

}  // namespace

CAD_TEST(new_arena_holds_nothing) {
  const Arena a;
  CAD_CHECK(a.block_count() == 0);
  CAD_CHECK(a.bytes_reserved() == 0);
  CAD_CHECK(a.bytes_used() == 0);
}

CAD_TEST(first_allocation_opens_a_default_block) {
  Arena a;
  void* p = a.allocate(1, 1);
  CAD_CHECK(p != nullptr);
  CAD_CHECK(addr(p) % kArenaMaxAlign == 0);  // offset 0 of a block
  CAD_CHECK(a.block_count() == 1);
  CAD_CHECK(a.bytes_reserved() == kArenaDefaultBlockSize);
  CAD_CHECK(a.bytes_used() == 1);
}

CAD_TEST(offsets_round_up_to_the_alignment) {
  Arena a(1024);
  char* p0 = static_cast<char*>(a.allocate(1, 1));   // offset 0
  void* p1 = a.allocate(8, 8);                       // offset 1 -> 8
  void* p2 = a.allocate(3, 1);                       // offset 16
  void* p3 = a.allocate(4, 4);                       // offset 19 -> 20
  void* p4 = a.allocate(1, 64);                      // offset 24 -> 64
  void* p5 = a.allocate(2, 2);                       // offset 65 -> 66
  void* p6 = a.allocate(16, 16);                     // offset 68 -> 80
  void* p7 = a.allocate(5, 32);                      // offset 96 -> 96
  CAD_CHECK(gap(p0, p1) == 8);
  CAD_CHECK(gap(p0, p2) == 16);
  CAD_CHECK(gap(p0, p3) == 20);
  CAD_CHECK(gap(p0, p4) == 64);
  CAD_CHECK(gap(p0, p5) == 66);
  CAD_CHECK(gap(p0, p6) == 80);
  CAD_CHECK(gap(p0, p7) == 96);
  CAD_CHECK(a.block_count() == 1);
  CAD_CHECK(a.bytes_used() == 1 + 8 + 3 + 4 + 1 + 2 + 16 + 5);  // padding not counted
}

CAD_TEST(every_supported_alignment_is_honored) {
  Arena a(4096);
  for (std::size_t align = 1; align <= kArenaMaxAlign; align *= 2) {
    a.allocate(1, 1);  // put the offset off any boundary
    void* p = a.allocate(3, align);
    CAD_CHECK(addr(p) % align == 0);
  }
}

CAD_TEST(a_block_can_be_filled_exactly) {
  Arena a(128);
  char* p = static_cast<char*>(a.allocate(100, 1));
  char* q = static_cast<char*>(a.allocate(28, 1));  // ends exactly at the capacity: still fits
  CAD_CHECK(q == p + 100);
  CAD_CHECK(a.block_count() == 1);
  void* r = a.allocate(0, 1);  // size 0 at the very end: start == cap still fits
  CAD_CHECK(r == p + 128);
  CAD_CHECK(a.block_count() == 1);
  void* s = a.allocate(1, 1);  // no room: new block
  CAD_CHECK(a.block_count() == 2);
  CAD_CHECK(addr(s) % kArenaMaxAlign == 0);
  CAD_CHECK(a.bytes_reserved() == 256);
  CAD_CHECK(a.bytes_used() == 129);
}

CAD_TEST(alignment_padding_can_push_into_a_new_block) {
  Arena a(128);
  char* p = static_cast<char*>(a.allocate(97, 1));
  // 97 rounds up to 128 for align 32: start == cap, and 1 byte does not fit.
  void* q = a.allocate(1, 32);
  CAD_CHECK(a.block_count() == 2);
  CAD_CHECK(addr(q) % kArenaMaxAlign == 0);
  CAD_CHECK(p != nullptr);
  // But a request that fits after padding stays in the block.
  Arena b(128);
  char* x = static_cast<char*>(b.allocate(90, 1));
  void* y = b.allocate(32, 32);  // 90 -> 96, 96 + 32 == 128 fits
  CAD_CHECK(y == x + 96);
  CAD_CHECK(b.block_count() == 1);
}

CAD_TEST(the_rest_of_a_full_block_is_never_revisited) {
  Arena a(128);
  char* first = static_cast<char*>(a.allocate(100, 1));
  char* second = static_cast<char*>(a.allocate(50, 1));  // does not fit in 28: new block
  CAD_CHECK(a.block_count() == 2);
  char* third = static_cast<char*>(a.allocate(20, 1));  // fits in the first's remainder, but the
  CAD_CHECK(third == second + 50);                       // current block is the second
  CAD_CHECK(a.block_count() == 2);
  CAD_CHECK(first != nullptr);
}

CAD_TEST(oversized_requests_get_a_block_of_their_own_size) {
  Arena a(128);
  char* big = static_cast<char*>(a.allocate(1000, 8));
  CAD_CHECK(addr(big) % kArenaMaxAlign == 0);
  CAD_CHECK(a.block_count() == 1);
  CAD_CHECK(a.bytes_reserved() == 1000);
  std::memset(big, 0x5a, 1000);  // the whole request is usable (asan checks the bounds)
  void* small = a.allocate(1, 1);  // the 1000-byte block is full: an ordinary block follows
  CAD_CHECK(a.block_count() == 2);
  CAD_CHECK(a.bytes_reserved() == 1128);
  CAD_CHECK(addr(small) % kArenaMaxAlign == 0);
  // An oversized request after a partly used block also opens its own block.
  void* big2 = a.allocate(129, 1);
  CAD_CHECK(a.block_count() == 3);
  CAD_CHECK(a.bytes_reserved() == 1128 + 129);
  CAD_CHECK(addr(big2) % kArenaMaxAlign == 0);
  // The next small request continues in the oversized block only if it fits there: it does not
  // (129 of 129 used), so another ordinary block opens.
  a.allocate(1, 1);
  CAD_CHECK(a.block_count() == 4);
  CAD_CHECK(a.bytes_reserved() == 1128 + 129 + 128);
}

CAD_TEST(zero_block_size_is_treated_as_one) {
  Arena a(0);
  void* p = a.allocate(0, 1);  // a 1-byte block, not a 0-byte one
  CAD_CHECK(p != nullptr);
  CAD_CHECK(a.block_count() == 1);
  CAD_CHECK(a.bytes_reserved() == 1);
  void* q = a.allocate(1, 1);  // fits in that byte
  CAD_CHECK(q == p);
  CAD_CHECK(a.block_count() == 1);
  a.allocate(1, 1);
  CAD_CHECK(a.block_count() == 2);
  CAD_CHECK(a.bytes_reserved() == 2);
}

CAD_TEST(zero_size_allocations) {
  Arena a(256);
  void* p = a.allocate(0, 1);  // opens the first block even for size 0
  CAD_CHECK(p != nullptr);
  CAD_CHECK(a.block_count() == 1);
  CAD_CHECK(a.bytes_used() == 0);
  void* q = a.allocate(0, 16);
  CAD_CHECK(q == p);  // offset 0 is already aligned and nothing was taken
  char* r = static_cast<char*>(a.allocate(1, 1));
  CAD_CHECK(r == static_cast<char*>(p));
  void* s = a.allocate(0, 8);  // offset 1 -> 8, takes nothing
  CAD_CHECK(s == r + 8);
  void* t = a.allocate(4, 4);  // offset stays 8 after the empty allocation
  CAD_CHECK(t == r + 8);
  CAD_CHECK(a.bytes_used() == 5);
}

CAD_TEST(reset_keeps_only_the_first_block_and_rewinds) {
  Arena a(128);
  void* p = a.allocate(10, 1);
  a.allocate(1000, 1);
  a.allocate(100, 1);
  CAD_CHECK(a.block_count() == 3);
  CAD_CHECK(a.bytes_used() == 1110);
  a.reset();
  CAD_CHECK(a.block_count() == 1);
  CAD_CHECK(a.bytes_reserved() == 128);
  CAD_CHECK(a.bytes_used() == 0);
  void* q = a.allocate(7, 4);
  CAD_CHECK(q == p);  // the first block, from offset 0
  void* r = a.allocate(1, 1);
  CAD_CHECK(gap(q, r) == 7);
  CAD_CHECK(a.bytes_used() == 8);
  // An oversized first block is the one kept.
  Arena b(64);
  void* big = b.allocate(500, 1);
  b.allocate(10, 1);
  b.reset();
  CAD_CHECK(b.block_count() == 1);
  CAD_CHECK(b.bytes_reserved() == 500);
  CAD_CHECK(b.allocate(300, 1) == big);
  CAD_CHECK(b.block_count() == 1);
}

CAD_TEST(reset_of_an_empty_arena_does_nothing) {
  Arena a;
  a.reset();
  CAD_CHECK(a.block_count() == 0);
  CAD_CHECK(a.bytes_reserved() == 0);
  CAD_CHECK(a.bytes_used() == 0);
  a.allocate(1, 1);
  CAD_CHECK(a.block_count() == 1);
}

CAD_TEST(allocate_array_uses_size_and_alignment_of_the_type) {
  Arena a(1024);
  char* c = static_cast<char*>(a.allocate(1, 1));
  double* d = a.allocate_array<double>(10);
  CAD_CHECK(addr(d) % alignof(double) == 0);
  CAD_CHECK(gap(c, d) == alignof(double));
  CAD_CHECK(a.bytes_used() == 1 + 10 * sizeof(double));
  for (int i = 0; i < 10; ++i) {
    d[i] = i * 0.5;
  }
  struct alignas(32) Wide {
    double v[3];
  };
  Wide* w = a.allocate_array<Wide>(2);
  CAD_CHECK(addr(w) % 32 == 0);
  CAD_CHECK(gap(c, w) == 96);  // 1 + 80 = 81 -> 96
  CAD_CHECK(a.bytes_used() == 1 + 80 + 2 * sizeof(Wide));
  std::uint16_t* none = a.allocate_array<std::uint16_t>(0);
  CAD_CHECK(none != nullptr);
  CAD_CHECK(a.bytes_used() == 1 + 80 + 2 * sizeof(Wide));
  CAD_CHECK_EXACT(d[9], 4.5);
}

CAD_TEST(random_allocations_never_overlap_or_overrun) {
  // Many allocations of random size and alignment, each filled with its own byte, then all checked.
  // An overlap shows up as a wrong byte; an overrun past a block shows up under AddressSanitizer.
  for (std::size_t block : {std::size_t{64}, std::size_t{200}, std::size_t{4096}}) {
    Arena a(block);
    Lcg rng{block};
    for (int round = 0; round < 3; ++round) {
      struct Item {
        unsigned char* p;
        std::size_t size;
        unsigned char tag;
      };
      std::vector<Item> items;
      std::size_t expected_used = 0;
      for (int i = 0; i < 2000; ++i) {
        const std::size_t size = static_cast<std::size_t>(rng.next() % 300);
        const std::size_t align = std::size_t{1} << (rng.next() % 7);  // 1 .. 64
        auto* p = static_cast<unsigned char*>(a.allocate(size, align));
        CAD_REQUIRE(p != nullptr);
        CAD_CHECK(addr(p) % align == 0);
        const auto tag = static_cast<unsigned char>(i % 251 + 1);
        std::memset(p, tag, size);
        items.push_back({p, size, tag});
        expected_used += size;
      }
      CAD_CHECK(a.bytes_used() == expected_used);
      std::size_t bad = 0;
      for (const Item& it : items) {
        for (std::size_t k = 0; k < it.size; ++k) {
          bad += (it.p[k] != it.tag) ? 1 : 0;
        }
      }
      CAD_CHECK(bad == 0);
      CAD_CHECK(a.bytes_reserved() >= expected_used);
      a.reset();
      CAD_CHECK(a.block_count() == 1);
    }
  }
}

CAD_TEST(same_calls_give_same_layout) {
  // Placement depends only on the call sequence: two arenas fed the same calls put every allocation
  // at the same block-relative offset, which here (one big block each) is the same distance from
  // the first allocation.
  Arena a(1 << 20);
  Arena b(1 << 20);
  Lcg ra{7};
  Lcg rb{7};
  const char* a0 = static_cast<const char*>(a.allocate(0, 64));
  const char* b0 = static_cast<const char*>(b.allocate(0, 64));
  std::size_t differ = 0;
  for (int i = 0; i < 1000; ++i) {
    const std::size_t sa = ra.next() % 100;
    const std::size_t aa = std::size_t{1} << (ra.next() % 7);
    const std::size_t sb = rb.next() % 100;
    const std::size_t ab = std::size_t{1} << (rb.next() % 7);
    const std::uintptr_t da = gap(a0, a.allocate(sa, aa));
    const std::uintptr_t db = gap(b0, b.allocate(sb, ab));
    differ += (da != db) ? 1 : 0;
  }
  CAD_CHECK(differ == 0);
  CAD_CHECK(a.block_count() == 1 && b.block_count() == 1);
}
