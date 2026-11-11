// euler_inverse.hpp — the inverse Euler operators: each one undoes a single operator of
// cad/topo/euler.hpp, for an operation that tries a construction step and backs out of it, and for
// the history/undo machinery later. The full list of inverses is in
// docs/algorithms/brep-validity-and-euler.md, section "Euler operators"; kev is the first of them.
//
// kev (kill edge and vertex) removes the spur edge mev added and the vertex at its free end. Count
// change: ΔV −1, ΔE −1; ΔF, ΔL, ΔS and ΔG are 0, so the count identity is unchanged and a body that
// was topologically valid is valid again once kev returns.
//
// Why c.next == p means the tip has no other edge. c and p are an edge's two coedges. In a manifold
// ring the coedge after the one entering a vertex leaves that vertex along the next edge around it;
// if that coedge is the same edge coming back (p enters the vertex c ends at, and the coedge after c
// is p itself), the vertex at which they meet has only this edge — it is the free end of a spur.
//
// Why the first rule wins when both rules hold. c.next == p and p.next == c together mean the ring is
// c and p alone, so both ends of the edge are free and the two rules name different vertices. The
// rule checked first fixes which one dies: e.coedge is the coedge mev stores, which is mev's c1, the
// use running out from the old vertex to the new one, so kev on an edge mev made kills the vertex
// mev added.
//
// The loop's `first`. It names a coedge of the loop, and both of the killed coedges are now dead, so
// when it names c or p it moves to nx — the coedge that followed the spur, which is alive, in this
// loop, and after the relink is the coedge after pv. Where `first` names any other coedge it stays.
// When the ring is c and p alone the loop holds no live coedge once they are dead, so it becomes an
// isolated-vertex loop again: `first` invalid and `vertex` = kept, which is what it held before mev
// gave it the two coedges.
//
// Append-only (docs/decisions/D-009). A killed record keeps its slot and every field but `alive`, and
// slots are never reused. kev sets alive = false on the edge, its two coedges and the tip, and changes
// no other field of those four.
//
// kev appends nothing, so no record moves and nothing is allocated: there is no reallocation hazard,
// and every record is read and written through `at`. Complexity O(1).
//
// Thread safety: kev writes b. No other access to b may overlap the call.
//
// Precondition: b has no topological defect (check_topology is empty), so the coedges of the edge and
// the loop and vertices they name are all in range.
//
// Only <optional> and cad/topo/body.hpp.
#pragma once

#include <optional>

#include "cad/topo/body.hpp"

namespace cad::topo {

// The entities kev touched.
struct KevResult {
  VertexId vertex;  // the vertex killed: the spur's tip
  VertexId kept;    // the spur's other end, still alive
  LoopId loop;      // the loop the spur's two coedges were in
};

// Kill edge e and the vertex at its free end: the inverse of mev. Count change: ΔV −1, ΔE −1;
// ΔF, ΔL, ΔS and ΔG are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, e) and at(b, e).alive;
//   2. with c = at(b, e).coedge and p = at(b, c).partner:
//      at(b, c).next == p or at(b, p).next == c   (e is a spur: one of its ends has no other edge).
// Which end is the tip (the first rule that holds wins):
//   - if at(b, c).next == p: tip = end(b, c), kept = start(b, c),
//                            pv = at(b, c).prev, nx = at(b, p).next   (the ring reads pv, c, p, nx)
//   - otherwise:             tip = end(b, p), kept = start(b, p),
//                            pv = at(b, p).prev, nx = at(b, c).next   (the ring reads pv, p, c, nx)
// l = at(b, c).loop.
// Relinking:
//   - if the ring is c and p only (at(b, c).next == p and at(b, p).next == c): at(b, l).first =
//     CoedgeId{} and at(b, l).vertex = kept (the loop becomes an isolated-vertex loop again).
//   - otherwise: at(b, pv).next = nx; at(b, nx).prev = pv; and if at(b, l).first is c or p,
//     at(b, l).first = nx.
// Killing: set alive = false on e, c, p and tip. No other field of those four records changes
// (D-009: a dead record keeps its fields). Nothing is appended.
// After mev(b, loop, after, p) returns r, kev(b, r.edge) kills r.vertex and restores every link mev
// changed, so every record that existed before mev is exactly as it was.
// Precondition: b has no topological defect (check_topology is empty).
inline std::optional<KevResult> kev(Body& b, EdgeId e) {
  if (!in_range(b, e) || !at(b, e).alive)
    return std::nullopt;
  const CoedgeId c = at(b, e).coedge;
  const CoedgeId p = at(b, c).partner;
  const bool c_first = (at(b, c).next == p);
  if (!c_first && at(b, p).next != c)
    return std::nullopt;

  // q is the coedge that ends at the tip and other its partner, so the ring reads pv, q, other, nx.
  const CoedgeId q = c_first ? c : p;
  const CoedgeId other = at(b, q).partner;
  const CoedgeId pv = at(b, q).prev;
  const CoedgeId nx = at(b, other).next;
  const VertexId tip = end(b, q);
  const VertexId kept = start(b, q);
  const LoopId loop = at(b, c).loop;

  if (c_first && at(b, p).next == c) {
    // The ring is c and p alone: the loop keeps no coedge, only the end that survives.
    at(b, loop).first = CoedgeId{};
    at(b, loop).vertex = kept;
  } else {
    at(b, pv).next = nx;
    at(b, nx).prev = pv;
    const CoedgeId first = at(b, loop).first;
    if (first == c || first == p)
      at(b, loop).first = nx;
  }
  at(b, e).alive = false;
  at(b, c).alive = false;
  at(b, p).alive = false;
  at(b, tip).alive = false;
  return KevResult{tip, kept, loop};
}

}  // namespace cad::topo
