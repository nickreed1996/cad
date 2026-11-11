// validate.hpp — the B-rep validity checker: the defect list and checks T1 to T5 (M3).
//
// What it is for. Every modeling operation's tests run this on the body the operation produced, so a
// broken body is caught where it is made instead of several operations later.
//
// The rules live in docs/algorithms/brep-validity-and-euler.md, section "Validity" — read that for
// what each code means. T1 (handle), T2 (ring), T3 (chain), T4 (partner) and T5 (manifold) are
// implemented; the other codes are declared now so the order of the list is fixed.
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
// what the edge names of SPEC 3.1.2 rely on.
//
// Order of the result. Defects come out by check, then by entity kind (vertex, edge, coedge, loop,
// face, shell, lump, body), then by ascending index within a kind. Each (code, kind, index) triple
// appears at most once: T1 reports a live entity once however many of its handle fields are bad, T2
// a broken coedge once and a loop whose ring fails once. A valid body gives an empty list.
//
// Why the checks are ordered, and why T2 to T5 may follow handles freely. check_topology runs T2 to
// T5 only when T1 found nothing, and T1 tests every handle stored in a live entity — so in a body
// that passed T1, every handle those checks follow names a live record: `next`, `prev` and `loop` of
// a live coedge, `first` of a live loop, `coedge` of a live edge, `partner` of a live coedge, `edge`
// of a live coedge. They do no range checks of their own. Called directly, check_rings, check_chains,
// check_partners and check_manifold have the same precondition: on a body that fails T1 they may
// follow a bad handle.
//
// Why the ring walk is bounded. A broken `next` chain can circle forever without reaching the loop's
// `first`, so the walk from `first` stops after N steps, N = b.coedges.size(). A ring through `first`
// has at most N coedges, so a walk that is not back at `first` after N steps never will be: it has
// entered a cycle that does not contain `first`.
//
// Dead entities (alive == false) are not checked. A killed record keeps its slot until `compact` and
// its fields may point anywhere; a live entity whose field points at a dead one is a defect. A dead
// coedge is not counted in its loop's ring either.
//
// Complexity: linear for a valid body — one pass over each array, plus the ring walks, which together
// visit each coedge once because every coedge of a valid body lies in exactly one ring. T4 adds a
// pass over the edges and one over the coedges, T5 a pass over the coedges that counts uses into a
// vector indexed by edge and one over the edges; no walks. For a broken body each walk stops after at
// most N steps, so the cost is bounded by N per loop: O(L*N) in the loop count.
//
// Thread safety: reads the body only, so concurrent checks of the same body are safe.
//
// Only <cstdint> and <vector>, cad/topo/body.hpp and cad/topo/handle.hpp.
#pragma once

#include <cstdint>
#include <vector>

#include "cad/topo/body.hpp"
#include "cad/topo/handle.hpp"

namespace cad::topo {

// Which rule a defect breaks (docs/algorithms/brep-validity-and-euler.md). handle, ring and chain are
// in use; the rest are declared now so the order of codes is fixed.
enum class DefectCode : std::uint8_t { handle, ring, chain, partner, manifold, owner, connected, euler };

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

// All topological checks in order: check_handles, and only when it found nothing, check_rings,
// check_chains, check_partners and check_manifold in that order (each later check runs whatever the
// earlier ones found) — T2 to T5 follow the handles T1 proved good. Returns the defects; empty when
// valid.
inline std::vector<Defect> check_topology(const Body& b) {
  std::vector<Defect> out;
  check_handles(b, out);
  if (out.empty()) {
    check_rings(b, out);
    check_chains(b, out);
    check_partners(b, out);
    check_manifold(b, out);
  }
  return out;
}

}  // namespace cad::topo
