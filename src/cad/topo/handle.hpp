// handle.hpp — typed 32-bit entity handles, the only way to name an entity inside a Body.
//
// What a handle is for. A Body keeps every entity of one solid in one array per kind (lumps,
// shells, faces, loops, coedges, edges, vertices), and an entity refers to another by a 32-bit
// index into that array, never by a pointer (docs/decisions/D-002). Pointers do not serialize, do
// not cross the C API, and their order depends on the allocator; an index does all three jobs and is
// 4 bytes.
//
// Why it is typed. The raw index is wrapped in Handle<Tag>, one empty tag struct per entity kind, so
// a face handle cannot be used to index the edge array: FaceId and EdgeId are different types with
// no conversion between them, and mixing them is a compile error rather than a wrong entity.
//
// The invalid handle. kInvalidIndex (0xFFFFFFFF) means "no entity". A default-constructed handle is
// invalid, so an unset reference is never accidentally a reference to entity 0. valid() only says
// the stored index is not that value; whether the index is in range for a given body and whether the
// entity is alive is the validity checker's question (cad/topo, T-056), not this header's.
//
// Scope and lifetime. Handles are local to one body: a handle from one body means nothing in
// another. A body is edited only while being built, and while that happens new entities are appended
// and killed ones are only marked dead — slots are never reused — so a handle keeps meaning the same
// entity for as long as the body exists (docs/decisions/D-009, "Handles and lifetime").
//
// Order. Comparison is on the index alone, and entity order is creation order, so ordering handles
// gives creation order. Nothing here orders by address or hash (docs/decisions/D-004): the same
// input gives the same handles in every build. The invalid handle is the largest index, so it sorts
// after every valid one.
//
// Everything is constexpr and noexcept, so handles and small tables of them can be built in constant
// expressions. Only <compare>, <cstddef> and <cstdint> are used; no project header is needed.
#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>

namespace cad::topo {

// The index value that means "no entity": the highest 32-bit value, and the index of a default
// handle. It is never a real entity index — make_handle refuses it and everything above it.
inline constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

// A typed index into one entity array of a Body.
// Tag is an empty struct naming the entity kind; it is never instantiated, only its type
// distinguishes one handle from another. Holds the raw index and nothing else, so a handle is 4
// bytes, standard-layout and trivially copyable. The default handle is invalid.
template <class Tag>
struct Handle {
  // Position in the entity array named by Tag, or kInvalidIndex.
  std::uint32_t index = kInvalidIndex;

  // True when this handle names some slot: index != kInvalidIndex.
  // Says nothing about whether the entity is alive or in range for a given body (the validity
  // checker tests that).
  constexpr bool valid() const noexcept { return index != kInvalidIndex; }

  // Equality by index alone. Two handles of the same kind are equal exactly when they index the
  // same slot; handles of different kinds are never comparable.
  friend constexpr bool operator==(Handle, Handle) noexcept = default;

  // Ordering by index, which is creation order. A total order (strong_ordering): the invalid handle
  // compares greater than every valid one.
  friend constexpr std::strong_ordering operator<=>(Handle, Handle) noexcept = default;
};

// One tag per entity kind (empty structs, never instantiated).
struct LumpTag {};
struct ShellTag {};
struct FaceTag {};
struct LoopTag {};
struct CoedgeTag {};
struct EdgeTag {};
struct VertexTag {};

// The handle of one entity kind.
using LumpId = Handle<LumpTag>;
using ShellId = Handle<ShellTag>;
using FaceId = Handle<FaceTag>;
using LoopId = Handle<LoopTag>;
using CoedgeId = Handle<CoedgeTag>;
using EdgeId = Handle<EdgeTag>;
using VertexId = Handle<VertexTag>;

// The handle for array position i (typically the size of the array before an append).
// In: i, a position in the entity array named by Tag. Out: the handle whose index is i.
// Edge case: i >= kInvalidIndex gives the invalid handle, so a body that outgrows 32 bits gets
// invalid handles rather than wrapped ones.
template <class Tag>
constexpr Handle<Tag> make_handle(std::size_t i) noexcept {
  if (i >= static_cast<std::size_t>(kInvalidIndex)) {
    return Handle<Tag>{};
  }
  return Handle<Tag>{static_cast<std::uint32_t>(i)};
}

}  // namespace cad::topo
