// validate.hpp — the B-rep validity checker: the defect list and checks T1 to T8 (M3).
//
// What it is for. Every modeling operation's tests run this on the body the operation produced, so a
// broken body is caught where it is made instead of several operations later.
//
// The rules live in docs/algorithms/brep-validity-and-euler.md, section "Validity" — read that for
// what each code means. T1 (handle), T2 (ring), T3 (chain), T4 (partner), T5 (manifold), T6 (owner),
// T7 (connected) and T8 (euler) are implemented — all the topological checks. This header does not
// read any geometry. The four codes after euler — kinds, range, ends and on_face — are the geometric
// checks G4, G1, G2 and G3, and live in cad/topo/validate_geometry.hpp.
//
// What T2 catches: a next/prev pair that no longer point at each other, a coedge whose `next` is in
// another loop, a ring that does not come back to its loop's `first`, and a ring that misses coedges
// that name that loop (or runs through coedges that name another). What T3 catches: a gap between two
// consecutive coedges, where one ends at a vertex the next does not start at.
//
// What T4 catches: a partner that is the coedge itself, a partner that does not point back, a
// partner on another edge, or a partner that runs the same way as its coedge; and an edge whose
// `coedge` belongs to another edge. What T5 catches: an edge used once, or three or more times —
// not manifold. Together they make every edge the boundary between exactly two face sides, which is
// what the edge names of SPEC 3.1.2 rely on. What T6 catches: a loop, face or shell whose owner field
// (`face`, `shell`, `lump`) disagrees with the list it is in; an entity in no list at all, in two
// lists, or twice in one; and a list that cycles. What T7 catches: a coedge whose partner lies in a
// face of another shell, and a shell made of two or more pieces that share no edge — including a face
// with no loops, which has no coedges and so connects to nothing. A partner that crosses into another
// shell joins nothing: faces connected only through a face of another shell are not connected, because
// that face is not part of this shell, so it cannot be the shared boundary that joins them. What T8
// catches: counts that no local rule sees, such as a stray loop that should not be there, or a face
// that should have been two. A shell is skipped when one of its faces has no loops or lies on a torus:
// such a face need not be a disk with holes, and the formula does not apply to that shell. The value
// must be even and at most 2 because x = 2(1 - G), where G is the number of handles and G >= 0: 2 for a
// sphere-like shell, 0 for a torus-like one, -2 for two handles.
//
// Order of the result. Defects come out by check, then by entity kind (vertex, edge, coedge, loop,
// face, shell, lump, body), then by ascending index within a kind. Each (code, kind, index) triple
// appears at most once: T1 reports a live entity once however many of its handle fields are bad, T2
// a broken coedge once and a loop whose ring fails once, T7 a crossing coedge once and a shell left
// in pieces once, T8 a shell once. A valid body gives an empty list.
//
// Why the checks are ordered, and why T2 to T8 may follow handles freely. check_topology runs T2 to
// T8 only when T1 found nothing, and T1 tests every handle stored in a live entity — so in a body
// that passed T1, every handle those checks follow names a live record: `next`, `prev` and `loop` of
// a live coedge, `first` of a live loop, `coedge` of a live edge, `partner` of a live coedge, `edge`
// of a live coedge, `face` of a live loop, `first_loop` of a live face, `shell` of a live face,
// `first_face` of a live shell, `first_shell` of a live lump, the body's `first_lump`, and the `next`
// of a live loop, face, shell and lump. They do no range checks of their own. Called directly,
// check_rings, check_chains, check_partners, check_manifold, check_owners, check_connected and
// check_euler have the same precondition: on a body that fails T1 they may follow a bad handle.
//
// Why the ring walk is bounded. A broken `next` chain can circle forever without reaching the loop's
// `first`, so the walk from `first` stops after N steps, N = b.coedges.size(). A ring through `first`
// has at most N coedges, so a walk that is not back at `first` after N steps never will be: it has
// entered a cycle that does not contain `first`.
//
// Why the owner walks are bounded. The four lists of T6 can cycle the same way, so a walk stops at an
// invalid handle or after size + 1 visits, size = the size of the array it walks. A list of that array
// holds at most `size` distinct entities, so the walk that reaches the bound visited one entity twice,
// and the count it recorded is what reports the duplicate.
//
// Dead entities (alive == false) are not checked. A killed record keeps its slot until `compact` and
// its fields may point anywhere; a live entity whose field points at a dead one is a defect. A dead
// coedge is not counted in its loop's ring either.
//
// Complexity: linear for a valid body — one pass over each array, plus the ring walks, which together
// visit each coedge once because every coedge of a valid body lies in exactly one ring. T4 adds a
// pass over the edges and one over the coedges, T5 a pass over the coedges that counts uses into a
// vector indexed by edge and one over the edges; no walks. T6 adds four walks over the loops, faces,
// shells and lumps, which visit each entity once for a valid body. T7 adds a pass over the coedges and
// one over the faces with a union-find; path halving without union by rank is O(n log n) at worst and
// near linear in practice. T8 adds passes over the faces, loops and edges and a sort of at most 2E + L
// (shell, vertex) pairs, so O(n log n) for it. For a broken body each walk stops after at most N
// steps, so the cost is bounded by N per loop: O(L*N) in the loop count, and by the array size plus
// one per face, shell and lump for T6.
//
// Thread safety: reads the body only, so concurrent checks of the same body are safe.
//
// The includes are <algorithm>, <cstdint>, <utility> and <vector>, plus cad/topo/body.hpp and
// cad/topo/handle.hpp.
#pragma once

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

#include "cad/topo/body.hpp"
#include "cad/topo/handle.hpp"

namespace cad::topo {

// Which rule a defect breaks (docs/algorithms/brep-validity-and-euler.md). handle to euler are the
// topological checks T1 to T8 (this header); kinds, range, ends and on_face the geometric checks G4,
// G1, G2 and G3 (cad/topo/validate_geometry.hpp). The order is fixed: it is the order of the result.
enum class DefectCode : std::uint8_t {
  handle, ring, chain, partner, manifold, owner, connected, euler, kinds, range, ends, on_face
};

// Which kind of entity a defect is about. body: the Body itself (index 0).
enum class EntityKind : std::uint8_t { vertex, edge, coedge, loop, face, shell, lump, body };

// One broken rule: the entity that breaks it.
struct Defect {
  DefectCode code = DefectCode::handle;
  EntityKind kind = EntityKind::body;
  std::uint32_t index = 0;
};

namespace detail {

// A handle field is "good" when it names a slot this body has (in_range) and that record is alive.
template <class Tag>
inline bool good(const Body& b, Handle<Tag> h) noexcept {
  return in_range(b, h) && at(b, h).alive;
}

// True when a required field is bad: it must be good, so anything else is a defect.
template <class Tag>
inline bool required_bad(const Body& b, Handle<Tag> h) noexcept {
  return !good(b, h);
}

// True when an optional field is bad: the invalid handle is allowed, a set handle must be good.
template <class Tag>
inline bool optional_bad(const Body& b, Handle<Tag> h) noexcept {
  return h.valid() && !good(b, h);
}

// True when a record holds at least one bad handle field, following the required/optional split of
// the layout (docs/decisions/D-009). Vertices have no handle fields, so they have no overload.
inline bool has_bad_handle(const Body& b, const Edge& e) noexcept {
  return required_bad(b, e.v0) || required_bad(b, e.v1) || required_bad(b, e.coedge);
}
inline bool has_bad_handle(const Body& b, const Coedge& c) noexcept {
  return required_bad(b, c.edge) || required_bad(b, c.loop) || required_bad(b, c.next) ||
         required_bad(b, c.prev) || required_bad(b, c.partner);
}
inline bool has_bad_handle(const Body& b, const Loop& l) noexcept {
  if (required_bad(b, l.face) || optional_bad(b, l.next)) {
    return true;
  }
  // Exactly one of first and vertex is set, and the one that is must be good.
  if (l.first.valid() == l.vertex.valid()) {
    return true;
  }
  return l.first.valid() ? required_bad(b, l.first) : required_bad(b, l.vertex);
}
inline bool has_bad_handle(const Body& b, const Face& f) noexcept {
  return required_bad(b, f.shell) || optional_bad(b, f.first_loop) || optional_bad(b, f.next);
}
inline bool has_bad_handle(const Body& b, const Shell& s) noexcept {
  return required_bad(b, s.lump) || required_bad(b, s.first_face) || optional_bad(b, s.next);
}
inline bool has_bad_handle(const Body& b, const Lump& l) noexcept {
  return required_bad(b, l.first_shell) || optional_bad(b, l.next);
}

// Appends {handle, kind, i} for each live record of one array that has a bad handle field, in
// ascending index order.
template <class Record>
inline void check_kind(const Body& b, const std::vector<Record>& a, EntityKind kind,
                       std::vector<Defect>& out) {
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].alive && has_bad_handle(b, a[i])) {
      out.push_back(Defect{DefectCode::handle, kind, static_cast<std::uint32_t>(i)});
    }
  }
}

// Walks one list of one array: from `first` through the member `next_link`, adding 1 to listed[i] for
// every visit of record i and setting bad[i] when wrong_owner(visited record) is true. Stops at an
// invalid handle or after a.size() + 1 visits: a list of this array that has not ended by then visited
// some record twice, and that visit is what makes its count more than 1. `first` and every handle the
// walk follows must name a slot of `a` (the precondition of check_owners). Reads a only.
template <class Record, class NextId, class WrongOwner>
inline void walk_list(const std::vector<Record>& a, NextId first, NextId Record::*next_link,
                      std::vector<std::uint32_t>& listed, std::vector<bool>& bad,
                      WrongOwner wrong_owner) {
  const std::size_t limit = a.size() + 1;
  std::size_t visits = 0;
  for (NextId h = first; h.valid() && visits < limit; h = a[h.index].*next_link) {
    ++listed[h.index];
    if (wrong_owner(a[h.index])) {
      bad[h.index] = true;
    }
    ++visits;
  }
}

// Appends {owner, kind, i} for each live record of one array marked bad — by an owner field that
// disagrees with the list it was visited in, or by a listed count that is not 1 — in ascending index
// order, at most once per record.
template <class Record>
inline void report_owners(const std::vector<Record>& a, const std::vector<std::uint32_t>& listed,
                          const std::vector<bool>& bad, EntityKind kind, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].alive && (bad[i] || listed[i] != 1u)) {
      out.push_back(Defect{DefectCode::owner, kind, static_cast<std::uint32_t>(i)});
    }
  }
}

// The root of x in the union-find of T7: the parent chain walked up to the node that is its own
// parent. Path halving — each visited node is made to point at its own grandparent on the way up —
// keeps the tree shallow. `parent` must have a slot for x; the union rule of check_connected keeps
// every parent below the array size, so the chain always ends. Writes parent.
inline std::uint32_t uf_root(std::vector<std::uint32_t>& parent, std::uint32_t x) {
  while (parent[x] != x) {
    parent[x] = parent[parent[x]];
    x = parent[x];
  }
  return x;
}

}  // namespace detail

// Check T1, the handle check, appending one Defect{handle, kind, i} for each live entity i with at
// least one bad handle (once per entity, however many of its fields are bad), then one
// Defect{handle, body, 0} if b.first_lump is bad. In: b, the body to check; out, appended to and not
// cleared. Entities are visited by kind in the order vertex, edge, coedge, loop, face, shell, lump,
// and by ascending index within a kind; dead entities are skipped. A handle field is good when it is
// in range and the record it points at is alive: required fields must be good, optional fields must
// be good or invalid. Reads b only, so concurrent checks of the same body are safe. Linear in the
// number of entities.
inline void check_handles(const Body& b, std::vector<Defect>& out) {
  detail::check_kind(b, b.edges, EntityKind::edge, out);
  detail::check_kind(b, b.coedges, EntityKind::coedge, out);
  detail::check_kind(b, b.loops, EntityKind::loop, out);
  detail::check_kind(b, b.faces, EntityKind::face, out);
  detail::check_kind(b, b.shells, EntityKind::shell, out);
  detail::check_kind(b, b.lumps, EntityKind::lump, out);
  if (detail::optional_bad(b, b.first_lump)) {
    out.push_back(Defect{DefectCode::handle, EntityKind::body, 0});
  }
}

// Check T2, the ring check, appending first one Defect{ring, coedge, i} for each live coedge i with
// any of: at(b, c.next).prev != i, at(b, c.prev).next != i, at(b, c.next).loop != c.loop; then one
// Defect{ring, loop, j} for each live loop j whose ring fails. In: b, the body to check; out,
// appended to and not cleared. Coedges are visited in ascending index order, then loops in ascending
// index order; dead entities are skipped. A loop's count is the number of live coedges whose `loop`
// is it. A loop whose `first` is invalid (an isolated-vertex loop) fails when its count is not 0;
// otherwise the walk below runs from `first` through `next`, stopping when it returns to `first` or
// after N steps (N = b.coedges.size(), the bound that ends a chain that never returns), and the loop
// passes when it came back to `first`, every coedge it visited names this loop, and the step count
// equals the count — so a ring of fewer coedges than the loop owns, or one that runs through another
// loop's coedges, fails. Precondition: b has no T1 defect, since the walk follows `next` unchecked.
// Reads b only. Linear for a valid body; at most N steps per loop otherwise.
inline void check_rings(const Body& b, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < b.coedges.size(); ++i) {
    const Coedge& c = b.coedges[i];
    const CoedgeId self{static_cast<std::uint32_t>(i)};
    if (c.alive && (at(b, c.next).prev != self || at(b, c.prev).next != self ||
                    at(b, c.next).loop != c.loop)) {
      out.push_back(Defect{DefectCode::ring, EntityKind::coedge, self.index});
    }
  }
  std::vector<std::uint32_t> count(b.loops.size(), 0u);
  for (const Coedge& c : b.coedges) {
    if (c.alive) {
      ++count[c.loop.index];
    }
  }
  const std::size_t n = b.coedges.size();
  for (std::size_t j = 0; j < b.loops.size(); ++j) {
    const Loop& l = b.loops[j];
    if (!l.alive) {
      continue;
    }
    bool bad = false;
    if (!l.first.valid()) {
      bad = count[j] != 0u;
    } else {
      const LoopId owner{static_cast<std::uint32_t>(j)};
      CoedgeId c = l.first;
      std::size_t steps = 0;
      bool same = true;
      do {
        if (at(b, c).loop != owner) {
          same = false;
        }
        ++steps;
        c = at(b, c).next;
      } while (c != l.first && steps != n);
      bad = !(c == l.first && same && steps == static_cast<std::size_t>(count[j]));
    }
    if (bad) {
      out.push_back(Defect{DefectCode::ring, EntityKind::loop, static_cast<std::uint32_t>(j)});
    }
  }
}

// Check T3, the chain check, appending one Defect{chain, coedge, i} for each live coedge i where
// end(b, i) != start(b, at(b, i).next) — consecutive coedges of the ring that do not meet at a
// vertex. In: b, the body to check; out, appended to and not cleared. Coedges are visited in
// ascending index order; dead entities are skipped. Precondition: b has no T1 defect, and coedge i
// and i's `next` are live, which is what `start` and `end` need for their edge. Reads b only. Linear
// in the coedge count.
inline void check_chains(const Body& b, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < b.coedges.size(); ++i) {
    if (!b.coedges[i].alive) {
      continue;
    }
    const CoedgeId self{static_cast<std::uint32_t>(i)};
    if (end(b, self) != start(b, at(b, self).next)) {
      out.push_back(Defect{DefectCode::chain, EntityKind::coedge, self.index});
    }
  }
}

// Check T4, the partner check, appending first one Defect{partner, edge, e} for each live edge e
// whose `coedge` is not a use of e — at(b, e.coedge).edge != e — then one Defect{partner, coedge, i}
// for each live coedge i whose partner p = at(b, c.partner) fails any of: c.partner != i,
// p.partner == i, p.edge == c.edge, p.reversed != c.reversed. In: b, the body to check; out, appended
// to and not cleared. Edges are visited in ascending index order, then coedges in ascending index
// order; dead entities are skipped. Together the two rules make each edge the boundary between
// exactly two face sides running opposite ways. Precondition: b has no T1 defect, since every handle
// read here (a live edge's `coedge`, a live coedge's `partner`) is followed unchecked. Reads b only.
// Linear: one pass over the edges and one over the coedges, with no walk.
inline void check_partners(const Body& b, std::vector<Defect>& out) {
  for (std::size_t e = 0; e < b.edges.size(); ++e) {
    const EdgeId self{static_cast<std::uint32_t>(e)};
    if (b.edges[e].alive && at(b, b.edges[e].coedge).edge != self) {
      out.push_back(Defect{DefectCode::partner, EntityKind::edge, self.index});
    }
  }
  for (std::size_t i = 0; i < b.coedges.size(); ++i) {
    const Coedge& c = b.coedges[i];
    if (!c.alive) {
      continue;
    }
    const Coedge& p = at(b, c.partner);
    const CoedgeId self{static_cast<std::uint32_t>(i)};
    if (c.partner == self || p.partner != self || p.edge != c.edge || p.reversed == c.reversed) {
      out.push_back(Defect{DefectCode::partner, EntityKind::coedge, self.index});
    }
  }
}

// Check T5, the manifold check, appending one Defect{manifold, edge, e} for each live edge e whose
// number of live coedges with `edge` equal to e is not 2. In: b, the body to check; out, appended to
// and not cleared. Edges are visited in ascending index order; dead edges and dead coedges do not
// count and are not checked. An edge used once borders one face, one used three or more times
// borders more than two: not manifold. Precondition: b has no T1 defect, since a live coedge's
// `edge` indexes the count array unchecked. Reads b only. Linear: one pass over the coedges to
// count, one over the edges.
inline void check_manifold(const Body& b, std::vector<Defect>& out) {
  std::vector<std::uint32_t> count(b.edges.size(), 0u);
  for (const Coedge& c : b.coedges) {
    if (c.alive) {
      ++count[c.edge.index];
    }
  }
  for (std::size_t e = 0; e < b.edges.size(); ++e) {
    if (b.edges[e].alive && count[e] != 2u) {
      out.push_back(Defect{DefectCode::manifold, EntityKind::edge, static_cast<std::uint32_t>(e)});
    }
  }
}

// Check T6, the owner check, walking the four ownership lists of b: for each live face the loops from
// its `first_loop` through Loop::next, for each live shell the faces from its `first_face` through
// Face::next, for each live lump the shells from its `first_shell` through Shell::next, and the lumps
// from b.first_lump through Lump::next. In: b, the body to check; out, appended to and not cleared.
// Each visit adds 1 to that entity's listed count; a visited loop whose `face` is not the face walked,
// a face whose `shell` is not the shell walked, or a shell whose `lump` is not the lump walked, is
// marked bad (lumps have no owner field). After the walks a live entity whose count is not 1 is marked
// bad too. Appends one Defect{owner, kind, i} for each live entity marked bad: loops, then faces, then
// shells, then lumps, ascending index within a kind, at most once per entity. Faces, shells and lumps
// are walked in ascending index order; dead entities start no walk and are not checked. A walk stops
// at an invalid handle or after (size of the array it walks) + 1 visits, the bound that ends a list
// that cycles. Precondition: b has no T1 defect, since every handle walked (a live face's
// `first_loop`, a live shell's `first_face`, a live lump's `first_shell`, b.first_lump, and the `next`
// links between them) is followed unchecked. Reads b only. Linear: each walk is bounded, and for a
// valid body every loop, face, shell and lump is visited once.
inline void check_owners(const Body& b, std::vector<Defect>& out) {
  std::vector<std::uint32_t> listed_loops(b.loops.size(), 0u);
  std::vector<std::uint32_t> listed_faces(b.faces.size(), 0u);
  std::vector<std::uint32_t> listed_shells(b.shells.size(), 0u);
  std::vector<std::uint32_t> listed_lumps(b.lumps.size(), 0u);
  std::vector<bool> bad_loops(b.loops.size(), false);
  std::vector<bool> bad_faces(b.faces.size(), false);
  std::vector<bool> bad_shells(b.shells.size(), false);
  std::vector<bool> bad_lumps(b.lumps.size(), false);
  for (std::size_t j = 0; j < b.faces.size(); ++j) {
    if (!b.faces[j].alive) {
      continue;
    }
    const FaceId owner{static_cast<std::uint32_t>(j)};
    detail::walk_list(b.loops, b.faces[j].first_loop, &Loop::next, listed_loops, bad_loops,
                      [owner](const Loop& l) { return l.face != owner; });
  }
  for (std::size_t j = 0; j < b.shells.size(); ++j) {
    if (!b.shells[j].alive) {
      continue;
    }
    const ShellId owner{static_cast<std::uint32_t>(j)};
    detail::walk_list(b.faces, b.shells[j].first_face, &Face::next, listed_faces, bad_faces,
                      [owner](const Face& f) { return f.shell != owner; });
  }
  for (std::size_t j = 0; j < b.lumps.size(); ++j) {
    if (!b.lumps[j].alive) {
      continue;
    }
    const LumpId owner{static_cast<std::uint32_t>(j)};
    detail::walk_list(b.shells, b.lumps[j].first_shell, &Shell::next, listed_shells, bad_shells,
                      [owner](const Shell& s) { return s.lump != owner; });
  }
  detail::walk_list(b.lumps, b.first_lump, &Lump::next, listed_lumps, bad_lumps,
                    [](const Lump&) { return false; });
  detail::report_owners(b.loops, listed_loops, bad_loops, EntityKind::loop, out);
  detail::report_owners(b.faces, listed_faces, bad_faces, EntityKind::face, out);
  detail::report_owners(b.shells, listed_shells, bad_shells, EntityKind::shell, out);
  detail::report_owners(b.lumps, listed_lumps, bad_lumps, EntityKind::lump, out);
}

// Check T7, the connected check, appending first one Defect{connected, coedge, i} for each live
// coedge i whose partner lies in a face of another shell, then one Defect{connected, shell, s} for
// each live shell s whose faces are not all joined through partners. In: b, the body to check; out,
// appended to and not cleared. Coedges are visited in ascending index order, then shells in ascending
// index order; dead entities are skipped, and each entity is reported at most once. A coedge's face is
// `face` of its loop — the field, not the face that lists the loop — and its partner's face the same
// way. Joined components come from union-find: a structure that starts with every face its own group
// and merges the two groups of each pair known to be neighbours, here the two faces of each non-crossing
// pair of partners, so two faces end in one group exactly when a chain of shared edges links them.
// A partner that crosses into another shell joins nothing: faces of one shell connected only through a
// face of another are not connected, since that other face is not part of this shell. A face with no
// loops has no coedges, so it joins nothing and is connected only when it is the shell's only face.
// Precondition: b has no T1 defect, since a live coedge's `loop` and `partner`, that partner's own
// `loop`, a loop's `face` and a face's `shell` are followed unchecked. Reads b only. One pass over the
// coedges and one over the faces; the union-find (path halving, no union by rank) makes it
// O(n log n) at worst.
inline void check_connected(const Body& b, std::vector<Defect>& out) {
  std::vector<bool> crossing(b.coedges.size(), false);
  for (std::size_t i = 0; i < b.coedges.size(); ++i) {
    const Coedge& c = b.coedges[i];
    if (!c.alive) {
      continue;
    }
    const FaceId mine = at(b, c.loop).face;
    const FaceId theirs = at(b, at(b, c.partner).loop).face;
    if (at(b, mine).shell != at(b, theirs).shell) {
      crossing[i] = true;
    }
  }
  std::vector<std::uint32_t> parent(b.faces.size());
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    parent[i] = static_cast<std::uint32_t>(i);
  }
  for (std::size_t i = 0; i < b.coedges.size(); ++i) {
    const Coedge& c = b.coedges[i];
    if (!c.alive || crossing[i]) {
      continue;
    }
    const std::uint32_t rx = detail::uf_root(parent, at(b, c.loop).face.index);
    const std::uint32_t ry = detail::uf_root(parent, at(b, at(b, c.partner).loop).face.index);
    if (rx != ry) {
      parent[(rx > ry) ? rx : ry] = (rx < ry) ? rx : ry;
    }
  }
  std::vector<std::uint32_t> shell_root(b.shells.size(), 0u);
  std::vector<bool> seen_shell(b.shells.size(), false);
  std::vector<bool> bad_shell(b.shells.size(), false);
  for (std::size_t j = 0; j < b.faces.size(); ++j) {
    if (!b.faces[j].alive) {
      continue;
    }
    const std::uint32_t s = b.faces[j].shell.index;
    const std::uint32_t r = detail::uf_root(parent, static_cast<std::uint32_t>(j));
    if (!seen_shell[s]) {
      seen_shell[s] = true;
      shell_root[s] = r;
    } else if (shell_root[s] != r) {
      bad_shell[s] = true;
    }
  }
  for (std::size_t i = 0; i < b.coedges.size(); ++i) {
    if (b.coedges[i].alive && crossing[i]) {
      out.push_back(Defect{DefectCode::connected, EntityKind::coedge, static_cast<std::uint32_t>(i)});
    }
  }
  for (std::size_t s = 0; s < b.shells.size(); ++s) {
    if (b.shells[s].alive && bad_shell[s]) {
      out.push_back(Defect{DefectCode::connected, EntityKind::shell, static_cast<std::uint32_t>(s)});
    }
  }
}

// Check T8, the Euler check, appending one Defect{euler, shell, s} for each live shell s that is not
// skipped and whose value x = V - E + 2F - L is more than 2 or odd. In: b, the body to check; out,
// appended to and not cleared. Shells are visited in ascending index order; dead entities are skipped.
// The counts are per shell: F is the live faces whose `shell` is s; L the live loops whose face's
// `shell` is s; E the live edges whose `coedge`'s loop's face's `shell` is s; V the distinct vertices
// used in s, collected as one (shell, vertex) pair for each of `v0` and `v1` of every edge counted in
// E and one for the `vertex` of every loop counted in L that has a valid `vertex` (an
// isolated-vertex loop), then sorted and deduplicated, so a vertex used many times counts once and a
// vertex shared by two shells counts in each. A shell is skipped when one of its live faces has an
// invalid `first_loop` (a full sphere: a face with no loops) or lies on a torus: such a face need not
// be a disk with holes, and the formula does not apply. x = 2(1 - G), where the genus G is the number
// of handles, so G >= 0 makes x even and at most 2: 2 for a sphere-like shell, 0 for a torus-like one,
// -2 for two handles. Precondition: b has no T1 defect, since a live edge's `coedge`, a live loop's
// `face` and a live face's `shell` are followed unchecked. Reads b only. Passes over the faces, loops
// and edges, plus a sort of at most 2E + L pairs: O(n log n).
inline void check_euler(const Body& b, std::vector<Defect>& out) {
  const std::size_t n = b.shells.size();
  std::vector<std::int64_t> faces(n, 0), loops(n, 0), edges(n, 0), verts(n, 0);
  std::vector<bool> skipped(n, false);
  for (const Face& f : b.faces) {
    if (!f.alive) {
      continue;
    }
    ++faces[f.shell.index];
    if (!f.first_loop.valid() || f.surface.kind == SurfaceKind::torus) {
      skipped[f.shell.index] = true;
    }
  }
  std::vector<std::pair<std::uint32_t, std::uint32_t>> used;
  for (const Loop& l : b.loops) {
    if (!l.alive) {
      continue;
    }
    const std::uint32_t s = at(b, l.face).shell.index;
    ++loops[s];
    if (l.vertex.valid()) {
      used.emplace_back(s, l.vertex.index);
    }
  }
  for (const Edge& e : b.edges) {
    if (!e.alive) {
      continue;
    }
    const std::uint32_t s = at(b, at(b, at(b, e.coedge).loop).face).shell.index;
    ++edges[s];
    used.emplace_back(s, e.v0.index);
    used.emplace_back(s, e.v1.index);
  }
  std::sort(used.begin(), used.end());
  used.erase(std::unique(used.begin(), used.end()), used.end());
  for (const auto& p : used) {
    ++verts[p.first];
  }
  for (std::size_t s = 0; s < n; ++s) {
    if (!b.shells[s].alive || skipped[s]) {
      continue;
    }
    const std::int64_t x = verts[s] - edges[s] + 2 * faces[s] - loops[s];
    if (x > 2 || x % 2 != 0) {
      out.push_back(Defect{DefectCode::euler, EntityKind::shell, static_cast<std::uint32_t>(s)});
    }
  }
}

// All topological checks in order: check_handles, and only when it found nothing, check_rings,
// check_chains, check_partners, check_manifold, check_owners, check_connected and check_euler in that
// order (each later check runs whatever the earlier ones found) — T2 to T8 follow the handles T1
// proved good. Returns the defects; empty when valid.
inline std::vector<Defect> check_topology(const Body& b) {
  std::vector<Defect> out;
  check_handles(b, out);
  if (out.empty()) {
    check_rings(b, out);
    check_chains(b, out);
    check_partners(b, out);
    check_manifold(b, out);
    check_owners(b, out);
    check_connected(b, out);
    check_euler(b, out);
  }
  return out;
}

}  // namespace cad::topo
