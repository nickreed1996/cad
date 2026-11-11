// euler.hpp — the first two Euler operators, mvfs and mev: how a body is built one step at a time
// (M3).
//
// What an Euler operator is. Each one edits a body under construction and states its count change
// (ΔV, ΔE, ΔF, ΔL, ΔS, ΔG). The changes keep V − E + 2F − L − 2S + 2G at the value it already had, so
// a body that was topologically valid is valid again once the operator returns: which is why every
// primitive (box, cylinder) is built as a sequence of them, with the validity checker
// (cad/topo/validate.hpp) passing after each step. The full table, the later operators and the
// inverses are in docs/algorithms/brep-validity-and-euler.md, section "Euler operators".
//
// The two here:
//   mvfs(p)              ΔV +1, ΔF +1, ΔL +1, ΔS +1: a lump, a shell, a face and an isolated-vertex
//                                              loop at a new vertex at p — the start of every body
//   mev(loop, after, p)  ΔV +1, ΔE +1: a new vertex at p and a spur edge to it from an existing
//                                              vertex of `loop`, used by two coedges
//
// Topology only. A new face gets no surface (SurfaceKind::none) and a new edge no curve
// (CurveKind::none with t0 = t1 = 0.0); the caller assigns the geometry afterwards. A new vertex or
// edge takes the body's tolerance b.tol.
//
// Append-only (docs/decisions/D-009). Each operator appends its new records — which is also the
// entity order, so the handles a result struct reports count up from 0 and never repeat — and links
// them. Nothing here reuses a slot or marks an entity dead.
//
// Failure. `mev` checks its preconditions first: if one fails it returns std::nullopt and the body is
// exactly as it was, with nothing appended and no link changed. `mvfs` always succeeds.
//
// The reallocation hazard. `add` appends to a std::vector, so a reference handed back by `at` before
// an `add` of the same entity kind dangles once that add reallocates. Both functions copy the fields
// they need into locals before appending and call `at` again afterwards. Neither is noexcept: a
// vector may allocate.
//
// Only <optional>, cad/math/point3.hpp and cad/topo/body.hpp.
#pragma once

#include <optional>

#include "cad/math/point3.hpp"
#include "cad/topo/body.hpp"

namespace cad::topo {

// The entities mvfs made.
struct MvfsResult {
  LumpId lump;
  ShellId shell;
  FaceId face;
  LoopId loop;
  VertexId vertex;
};

// Make a new lump with one shell, one face and one isolated-vertex loop at a new vertex at p, giving
// the body its first lump, or a further one. Count change: ΔV +1, ΔF +1, ΔL +1, ΔS +1.
// Appends, in this order: lump, shell, face, loop, vertex. Fields:
//   lump:   first_shell = shell, next invalid
//   shell:  lump = lump, first_face = face, next invalid
//   face:   surface = SurfaceRef{} (none), reversed = false, shell = shell, first_loop = loop,
//           next invalid
//   loop:   face = face, first invalid, vertex = vertex, next invalid
//   vertex: point = p, tol = b.tol
// The new lump goes at the end of the body's lump list: if b.first_lump is invalid it becomes
// b.first_lump; otherwise follow `next` from b.first_lump to the lump whose next is invalid and set
// that lump's next to the new one — so the list order is creation order. Always succeeds.
// Precondition for the walk: b.first_lump is invalid or names a lump of b, as mvfs leaves it.
inline MvfsResult mvfs(Body& b, cad::math::Point3 p) {
  // The lump whose `next` takes the new one; invalid when the list is empty.
  LumpId prev{};
  if (b.first_lump.valid()) {
    prev = b.first_lump;
    while (at(b, prev).next.valid())
      prev = at(b, prev).next;
  }
  // The handles the new records will get, needed to link the chain before the records exist.
  const LumpId lump = make_handle<LumpTag>(b.lumps.size());
  const ShellId shell = make_handle<ShellTag>(b.shells.size());
  const FaceId face = make_handle<FaceTag>(b.faces.size());
  const LoopId loop = make_handle<LoopTag>(b.loops.size());
  const VertexId vertex = make_handle<VertexTag>(b.vertices.size());
  const double tol = b.tol;

  add(b, Lump{shell, LumpId{}, true});
  if (prev.valid())
    at(b, prev).next = lump;
  else
    b.first_lump = lump;
  add(b, Shell{lump, face, ShellId{}, true});
  add(b, Face{SurfaceRef{}, false, shell, loop, FaceId{}, true});
  add(b, Loop{face, CoedgeId{}, vertex, LoopId{}, true});
  add(b, Vertex{p, tol, true});
  return {lump, shell, face, loop, vertex};
}

// The entities mev made.
struct MevResult {
  VertexId vertex;
  EdgeId edge;
  CoedgeId c1;  // forward, from the old vertex out to the new one
  CoedgeId c2;  // reversed, back
};

// Make a new vertex at p and a spur edge to it from an existing vertex of `loop`. Count change:
// ΔV +1, ΔE +1; the loop keeps its coedges, so ΔF, ΔL, ΔS and ΔG are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, loop) and at(b, loop).alive;
//   2. if `after` is invalid: the loop is an isolated-vertex loop (its `first` is invalid) and
//      in_range(b, loop.vertex);
//      if `after` is valid: in_range(b, after), at(b, after).alive and at(b, after).loop == loop.
// The spur starts at from = (after invalid ? loop.vertex : end(b, after)).
// Appends, in this order: vertex V, edge E, coedge c1, coedge c2. Fields:
//   V:  point = p, tol = b.tol
//   E:  curve = CurveRef{} (none), t0 = 0.0, t1 = 0.0, v0 = from, v1 = V, coedge = c1, tol = b.tol
//   c1: edge = E, loop = loop, reversed = false, partner = c2, next = c2
//   c2: edge = E, loop = loop, reversed = true, partner = c1, prev = c1
// Linking into the loop:
//   - after invalid: c1.prev = c2 and c2.next = c1 (a ring of two); loop.first = c1 and
//     loop.vertex = invalid (the loop no longer holds a vertex).
//   - after valid: let nx = the old at(b, after).next. c1.prev = after, after.next = c1,
//     c2.next = nx, nx.prev = c2. (When after is the only coedge of its loop, nx == after.)
// The ring then reads ..., after, c1, c2, nx, ... and every coedge still meets the next one at a
// vertex: end(after) = from = start(c1), end(c1) = V = start(c2), end(c2) = from = start(nx).
// Precondition for the relink: `after` is in a ring, so at(b, after).next names a coedge.
inline std::optional<MevResult> mev(Body& b, LoopId loop, CoedgeId after, cad::math::Point3 p) {
  if (!in_range(b, loop) || !at(b, loop).alive)
    return std::nullopt;
  const Loop lp = at(b, loop);
  if (after.valid()) {
    if (!in_range(b, after) || !at(b, after).alive || at(b, after).loop != loop)
      return std::nullopt;
  } else if (lp.first.valid() || !in_range(b, lp.vertex)) {
    return std::nullopt;
  }

  // Everything read out of records has to be read before the appends below, which may reallocate.
  const CoedgeId nx = after.valid() ? at(b, after).next : CoedgeId{};
  const VertexId from = after.valid() ? end(b, after) : lp.vertex;
  const double tol = b.tol;

  const VertexId vertex = add(b, Vertex{p, tol, true});
  const CoedgeId c1 = make_handle<CoedgeTag>(b.coedges.size());
  const CoedgeId c2 = make_handle<CoedgeTag>(b.coedges.size() + 1);
  const EdgeId edge = add(b, Edge{CurveRef{}, 0.0, 0.0, from, vertex, c1, tol, true});
  add(b, Coedge{edge, loop, c2, after.valid() ? after : c2, c2, false, true});
  add(b, Coedge{edge, loop, after.valid() ? nx : c1, c1, c1, true, true});

  if (after.valid()) {
    at(b, after).next = c1;
    at(b, nx).prev = c2;
  } else {
    at(b, loop).first = c1;
    at(b, loop).vertex = VertexId{};
  }
  return MevResult{vertex, edge, c1, c2};
}

}  // namespace cad::topo
