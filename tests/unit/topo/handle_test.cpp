// handle_test.cpp — acceptance tests for T-054: typed handles in cad/topo/handle.hpp.
//
// - the default handle is invalid; make_handle gives index i, or invalid at and above kInvalidIndex;
// - equality and ordering by index;
// - handles of different kinds are different types with no conversion;
// - a handle is 4 bytes, trivially copyable and usable in constant expressions.
#include "cad/topo/handle.hpp"
#include "cad_test.hpp"

#include <compare>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace t = cad::topo;
using t::EdgeId;
using t::FaceId;
using t::VertexId;

static_assert(t::kInvalidIndex == 0xFFFFFFFFu);
static_assert(sizeof(FaceId) == 4);
static_assert(std::is_trivially_copyable_v<FaceId>);
static_assert(std::is_standard_layout_v<FaceId>);
static_assert(!std::is_convertible_v<FaceId, EdgeId>);
static_assert(!std::is_convertible_v<EdgeId, FaceId>);
static_assert(!std::is_convertible_v<std::uint32_t, VertexId>);
static_assert(!std::is_same_v<t::LumpId, t::ShellId>);
static_assert(!std::is_same_v<t::LoopId, t::CoedgeId>);
static_assert(std::is_same_v<t::Handle<t::VertexTag>, VertexId>);
static_assert(std::is_same_v<t::Handle<t::CoedgeTag>, t::CoedgeId>);
static_assert(std::is_same_v<t::Handle<t::LumpTag>, t::LumpId>);
static_assert(std::is_same_v<t::Handle<t::ShellTag>, t::ShellId>);
static_assert(std::is_same_v<t::Handle<t::FaceTag>, FaceId>);
static_assert(std::is_same_v<t::Handle<t::LoopTag>, t::LoopId>);
static_assert(std::is_same_v<t::Handle<t::EdgeTag>, EdgeId>);
static_assert(!FaceId{}.valid());
static_assert(FaceId{}.index == t::kInvalidIndex);
static_assert(t::make_handle<t::FaceTag>(7).index == 7);
static_assert(t::make_handle<t::FaceTag>(7).valid());
static_assert(noexcept(t::make_handle<t::EdgeTag>(0)));
static_assert(noexcept(FaceId{}.valid()));
static_assert(std::is_same_v<decltype(t::make_handle<t::EdgeTag>(0)), EdgeId>);

CAD_TEST(default_and_make) {
  const FaceId none{};
  CAD_CHECK(!none.valid());
  CAD_CHECK(none.index == 0xFFFFFFFFu);
  const FaceId f0 = t::make_handle<t::FaceTag>(0);
  CAD_CHECK(f0.valid());
  CAD_CHECK(f0.index == 0u);
  CAD_CHECK(t::make_handle<t::VertexTag>(123456).index == 123456u);
  // The last valid index, then the invalid value itself, then beyond 32 bits.
  CAD_CHECK(t::make_handle<t::EdgeTag>(std::size_t{0xFFFFFFFEu}).index == 0xFFFFFFFEu);
  CAD_CHECK(t::make_handle<t::EdgeTag>(std::size_t{0xFFFFFFFEu}).valid());
  CAD_CHECK(!t::make_handle<t::EdgeTag>(std::size_t{0xFFFFFFFFu}).valid());
  if constexpr (sizeof(std::size_t) > 4) {
    // 2^32 would wrap to 0 and 2^32 + 5 to 5 if truncated.
    const std::size_t big = std::size_t{1} << 32;
    CAD_CHECK(!t::make_handle<t::EdgeTag>(big).valid());
    CAD_CHECK(!t::make_handle<t::EdgeTag>(big + 5).valid());
    CAD_CHECK(t::make_handle<t::EdgeTag>(big + 5).index == t::kInvalidIndex);
  }
  // A handle built from an index directly behaves the same.
  CAD_CHECK((VertexId{3}).valid());
  CAD_CHECK(!(VertexId{t::kInvalidIndex}).valid());
}

CAD_TEST(compare_by_index) {
  const EdgeId a = t::make_handle<t::EdgeTag>(2);
  const EdgeId b = t::make_handle<t::EdgeTag>(5);
  const EdgeId a2{2};
  CAD_CHECK(a == a2);
  CAD_CHECK(!(a != a2));
  CAD_CHECK(a != b);
  CAD_CHECK(a < b);
  CAD_CHECK(b > a);
  CAD_CHECK(a <= a2);
  CAD_CHECK((a <=> b) == std::strong_ordering::less);
  CAD_CHECK((b <=> a) == std::strong_ordering::greater);
  CAD_CHECK((a <=> a2) == std::strong_ordering::equal);
  // The invalid handle sorts after every valid one.
  CAD_CHECK(b < EdgeId{});
  CAD_CHECK(EdgeId{} == EdgeId{});
}

namespace {
// constexpr use: a small table indexed by handles.
constexpr std::uint32_t sum_valid(const FaceId* h, int n) {
  std::uint32_t s = 0;
  for (int i = 0; i < n; ++i) s += h[i].valid() ? h[i].index : 0u;
  return s;
}
constexpr FaceId kTable[3] = {t::make_handle<t::FaceTag>(4), FaceId{}, t::make_handle<t::FaceTag>(9)};
static_assert(sum_valid(kTable, 3) == 13);
}  // namespace

CAD_TEST(constexpr_table) { CAD_CHECK(sum_valid(kTable, 3) == 13u); }
