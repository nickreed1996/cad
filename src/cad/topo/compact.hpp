// compact.hpp — removes every dead record of a Body and renumbers the live ones (T-435).
//
// What this is for. While a body is built nothing is removed: a killed entity keeps its slot with
// `alive` = false and its slot is never reused, so a handle keeps meaning the same entity (D-009).
// A finished part can therefore hold dead records — a through hole leaves a dead face (D-065
// point 8) — and everything that reads a record list (the face count, the names, the checks, the
// writers) would have to test `alive` everywhere. `compact` is the one step that removes the dead
// records, so after it every record in every array is live and no list walk needs the test.
//
// The rule, exactly:
// 1. For each kind (lumps, shells, faces, loops, coedges, edges, vertices), the new index of a live
//    record is the number of live records of that kind before it; a dead record has no new index.
// 2. Every kind's vector becomes its live records in their old order. Every handle field of every
//    kept record — and `b.first_lump` — becomes the new index of the record it names; a handle that
//    is invalid, out of range, or names a dead record becomes invalid (a default Handle).
// 3. The geometry arrays (planes ... ellipses) are not changed: a SurfaceRef or CurveRef keeps its
//    index. Nothing else of a kept record changes — `alive` stays true, as do t0/t1, the tolerances,
//    `reversed` and `point`.
// 4. The returned CompactMap holds the new index of each old face, kInvalidIndex for a dead one.
//
// Why order is kept. Lists walk the same records in the same order, so a writer that numbers in
// visiting order writes the same text before and after (D-004). The geometry arrays are shared by
// reference, so they may hold entries no live record uses; that is harmless, and an index into them
// must not move.
//
// Handles and lifetime. The renumbering breaks every handle the caller kept into the old numbering,
// so compact is a separate step, run only when no such handle is kept (D-009): a caller that needs
// to carry per-face data across uses the returned face map, which is why it is the face kind that
// comes back rather than all seven.
//
// Cost: O(records) — one pass per kind over its own array, and one temporary index map per kind.
// The vectors shrink in place; no record is reordered.
//
// Thread safety: writes `b` and nothing else. Compacting a body another thread reads or writes is a
// data race; compacting different bodies in parallel is fine.
//
// Only <cstddef>, <cstdint> and <vector>, cad/topo/body.hpp and cad/topo/handle.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/topo/body.hpp"
#include "cad/topo/handle.hpp"

namespace cad::topo {

// Where the old faces ended up after a `compact`: faces[old index] is the new index, or
// kInvalidIndex for a face that was dead. The size is the old number of faces, so a caller moves a
// per-face array along with `result.faces[new index] = moved[old index]`.
struct CompactMap {
  std::vector<std::uint32_t> faces;
};

namespace detail {

// new_index[i] is the position old record i takes in the compacted array — the number of live
// records of this kind before it — and kInvalidIndex when record i is dead.
template <class Rec>
inline std::vector<std::uint32_t> compact_index_map(const std::vector<Rec>& recs) {
  std::vector<std::uint32_t> new_index(recs.size(), kInvalidIndex);
  std::uint32_t kept = 0;
  for (std::size_t i = 0; i < recs.size(); ++i) {
    if (recs[i].alive) {
      new_index[i] = kept;
      ++kept;
    }
  }
  return new_index;
}

// The same handle in the new numbering. An invalid handle, an index at or past the end of the old
// array, and an index of a dead record all give the invalid handle.
template <class Tag>
inline Handle<Tag> compact_remap(const std::vector<std::uint32_t>& new_index,
                                 Handle<Tag> h) noexcept {
  if (!h.valid() || static_cast<std::size_t>(h.index) >= new_index.size()) {
    return Handle<Tag>{};
  }
  const std::uint32_t kept = new_index[h.index];
  if (kept == kInvalidIndex) {
    return Handle<Tag>{};
  }
  return Handle<Tag>{kept};
}

// Replaces one kind's array with its live records in their old order. `fix` rewrites the handle
// fields of a copy of each kept record before it is stored, so it reads only old numbering. Only
// `alive` decides which records survive; nothing else is dropped or reordered.
template <class Rec, class Fix>
inline void compact_kind(std::vector<Rec>& recs, Fix fix) {
  std::size_t kept = 0;
  for (std::size_t old = 0; old < recs.size(); ++old) {
    if (!recs[old].alive) {
      continue;
    }
    Rec record = recs[old];
    fix(record);
    recs[kept] = record;
    ++kept;
  }
  recs.resize(kept);
}

}  // namespace detail

// Removes every dead record of `b` and renumbers the live ones, keeping their order and everything
// of them that is not a handle (rule in this file's header). In: a body, edited in place. Out: the
// new index of each old face, kInvalidIndex for a dead one, sized by the old face count. Links that
// named a dead or out-of-range record become invalid, so a chain ends there rather than at a dead
// record; a body whose links were all valid and live keeps that property, and its `next` chains stay
// in creation order. Cost O(records). Writes `b` only.
inline CompactMap compact(Body& b) {
  // Every map is read-only from here on, so each kind can be rewritten in any order.
  CompactMap result;
  result.faces = detail::compact_index_map(b.faces);
  const std::vector<std::uint32_t> lump_map = detail::compact_index_map(b.lumps);
  const std::vector<std::uint32_t> shell_map = detail::compact_index_map(b.shells);
  const std::vector<std::uint32_t> loop_map = detail::compact_index_map(b.loops);
  const std::vector<std::uint32_t> coedge_map = detail::compact_index_map(b.coedges);
  const std::vector<std::uint32_t> edge_map = detail::compact_index_map(b.edges);
  const std::vector<std::uint32_t> vertex_map = detail::compact_index_map(b.vertices);
  const std::vector<std::uint32_t>& face_map = result.faces;

  b.first_lump = detail::compact_remap(lump_map, b.first_lump);

  detail::compact_kind(b.lumps, [&](Lump& r) {
    r.first_shell = detail::compact_remap(shell_map, r.first_shell);
    r.next = detail::compact_remap(lump_map, r.next);
  });
  detail::compact_kind(b.shells, [&](Shell& r) {
    r.lump = detail::compact_remap(lump_map, r.lump);
    r.first_face = detail::compact_remap(face_map, r.first_face);
    r.next = detail::compact_remap(shell_map, r.next);
  });
  detail::compact_kind(b.faces, [&](Face& r) {
    r.shell = detail::compact_remap(shell_map, r.shell);
    r.first_loop = detail::compact_remap(loop_map, r.first_loop);
    r.next = detail::compact_remap(face_map, r.next);
  });
  detail::compact_kind(b.loops, [&](Loop& r) {
    r.face = detail::compact_remap(face_map, r.face);
    r.first = detail::compact_remap(coedge_map, r.first);
    r.vertex = detail::compact_remap(vertex_map, r.vertex);
    r.next = detail::compact_remap(loop_map, r.next);
  });
  detail::compact_kind(b.coedges, [&](Coedge& r) {
    r.edge = detail::compact_remap(edge_map, r.edge);
    r.loop = detail::compact_remap(loop_map, r.loop);
    r.next = detail::compact_remap(coedge_map, r.next);
    r.prev = detail::compact_remap(coedge_map, r.prev);
    r.partner = detail::compact_remap(coedge_map, r.partner);
  });
  detail::compact_kind(b.edges, [&](Edge& r) {
    r.v0 = detail::compact_remap(vertex_map, r.v0);
    r.v1 = detail::compact_remap(vertex_map, r.v1);
    r.coedge = detail::compact_remap(coedge_map, r.coedge);
  });
  detail::compact_kind(b.vertices, [](Vertex& r) { (void)r; });

  return result;
}

}  // namespace cad::topo
