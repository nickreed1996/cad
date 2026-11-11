// validate.hpp — the B-rep validity checker: the defect list and check T1, the handle check (M3).
//
// What it is for. Every modeling operation's tests run this on the body the operation produced, so a
// broken body is caught where it is made instead of several operations later.
//
// The rules live in docs/algorithms/brep-validity-and-euler.md, section "Validity" — read that for
// what each code means. Only T1 (handle) is implemented so far; the other codes are declared now so
// the order of the list is fixed.
//
// Order of the result. Defects come out by check, then by entity kind (vertex, edge, coedge, loop,
// face, shell, lump, body), then by ascending index within a kind. Each (code, kind, index) triple
// appears at most once: T1 reports a live entity once however many of its handle fields are bad. A
// valid body gives an empty list, and nothing here follows a handle out of range.
//
// Why the checks are ordered. T1 tests every handle stored in a live entity, so T2 and the checks
// after it may run only on a body that passed T1: they then follow handles freely without range
// checks of their own.
//
// Dead entities (alive == false) are not checked. A killed record keeps its slot until `compact` and
// its fields may point anywhere; a live entity whose field points at a dead one is a defect.
//
// Complexity: linear in the number of entities — one pass over each array, O(1) per record.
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

// Which rule a defect breaks (docs/algorithms/brep-validity-and-euler.md). Only handle is used so
// far; the rest are declared now so the order of codes is fixed.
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

// All topological checks in order. For now: check_handles. Returns the defects; empty when valid.
inline std::vector<Defect> check_topology(const Body& b) {
  std::vector<Defect> out;
  check_handles(b, out);
  return out;
}

}  // namespace cad::topo
