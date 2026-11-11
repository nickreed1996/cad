// euler.hpp — the first three Euler operators, mvfs, mev and mef: how a body is built one step at a
// time (M3).
//
// What an Euler operator is. Each one edits a body under construction and states its count change
// (ΔV, ΔE, ΔF, ΔL, ΔS, ΔG). The changes keep V − E + 2F − L − 2S + 2G at the value it already had, so
// a body that was topologically valid is valid again once the operator returns: which is why every
// primitive (box, cylinder) is built as a sequence of them, with the validity checker
// (cad/topo/validate.hpp) passing after each step. The full table, the later operators and the
// inverses are in docs/algorithms/brep-validity-and-euler.md, section "Euler operators".
//
// The three here:
//   mvfs(p)              ΔV +1, ΔF +1, ΔL +1, ΔS +1: a lump, a shell, a face and an isolated-vertex
//                                              loop at a new vertex at p — the start of every body
//   mev(loop, after, p)  ΔV +1, ΔE +1: a new vertex at p and a spur edge to it from an existing
//                                              vertex of `loop`, used by two coedges
//   mef(loop, a, z)      ΔE +1, ΔF +1, ΔL +1: a new edge from end(a) to end(z) across `loop`,
//                                              splitting the loop and its face in two
// With these three a polyhedron without holes can be built entirely: a triangle is mvfs, mev, mev,
// mef, and a tetrahedron adds one mev and two mef.
//
// Topology only. A new edge gets no curve (CurveKind::none with t0 = t1 = 0.0) and the face mvfs
// makes no surface (SurfaceKind::none); the mef face copies the surface reference and sense of the
// face it splits, because both halves lie on that same surface. The caller assigns the geometry
// afterwards. A new vertex or edge takes the body's tolerance b.tol.
//
// Append-only (docs/decisions/D-009). Each operator appends its new records, so creation order is
// entity order and each new record's handle is its array's size before the append; then it links
// them. Nothing here reuses a slot or marks an entity dead.
//
// Failure. `mev` and `mef` check their preconditions first: if one fails it returns std::nullopt and
// the body is exactly as it was, with nothing appended and no link changed. `mvfs` always succeeds.
//
// The reallocation hazard. `add` appends to a std::vector, so a reference handed back by `at` before
// an `add` of the same entity kind dangles once that add reallocates. All three copy the fields they
// need into locals before appending and call `at` again afterwards: `mev` reads the coedge it
// relinks first, `mef` reads the old face before appending the new one and the old loop before
// appending the new one. None is noexcept: a vector may allocate.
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

// The entities mef made.
struct MefResult {
  EdgeId edge;
  CoedgeId n1;  // forward, in the old loop
  CoedgeId n2;  // reversed, in the new loop
  FaceId face;  // the new face
  LoopId loop;  // the new loop (of the new face)
};

// Make a new edge from end(a) to end(z) across `loop`, splitting the loop and its face in two: the
// old loop keeps the ring that runs through n1, a new loop of a new face takes the ring through n2.
// Count change: ΔE +1, ΔF +1, ΔL +1; ΔV, ΔS and ΔG are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, loop), at(b, loop).alive, and in_range(b, at(b, loop).face);
//   2. a and z both invalid: the loop is an isolated-vertex loop (`first` invalid) and
//      in_range(b, loop.vertex);
//      a and z both valid: loop.first is valid, and for each of a and z: in_range, alive, and its
//      `loop` is `loop`;
//      exactly one of a, z valid: fail.
// Let va = (a valid ? end(b, a) : loop.vertex) and vz = (z valid ? end(b, z) : loop.vertex), so the
// new edge runs from va to vz (from the loop's own vertex when it holds one).
// Appends, in this order: edge E, coedge n1, coedge n2, face F, loop L. Fields:
//   E:  curve = CurveRef{} (none), t0 = 0.0, t1 = 0.0, v0 = va, v1 = vz, coedge = n1, tol = b.tol
//   n1: edge = E, loop = loop, reversed = false, partner = n2
//   n2: edge = E, loop = L, reversed = true, partner = n1
//   F:  surface, reversed and shell copied from the old face (at(b, loop).face) — topology only:
//       both halves lie on the old face's surface, and the caller assigns geometry afterwards —
//       first_loop = L, next = the old face's old next
//   L:  face = F, first = n2, vertex invalid, next invalid
// Then old face.next = F, so the new face joins the shell's face list right after the old one.
// Linking, where an = the old at(b, a).next and zn = the old at(b, z).next, both read before any
// change, and the two new coedges' own next and prev are set as they are appended:
//   - a and z invalid (isolated vertex): n1.next = n1.prev = n1 and n2.next = n2.prev = n2 (two
//     rings of one closed edge); loop.first = n1, loop.vertex = invalid.
//   - a == z (E is closed at that vertex): n1.prev = a, n1.next = an, a.next = n1, an.prev = n1;
//     n2.next = n2.prev = n2 (the new loop is n2 alone); loop.first = n1.
//   - a != z: n1.prev = a, n1.next = zn, a.next = n1, zn.prev = n1; n2.prev = z, n2.next = an,
//     z.next = n2, an.prev = n2; loop.first = n1; then walk from an through `next` up to (but not
//     including) n2, setting each coedge's `loop` to L — those are exactly the coedges that move
//     from the old loop to the new one.
// The old loop's ring then reads a, n1, zn, ..., back to a; the new one an, ..., z, n2 (or n2 alone).
// The reallocation hazard again: the old face is read into a local before F is appended, and the old
// loop before L is, so no reference survives an append of its own kind.
// Precondition for the relink and the walk: the loop's ring is well formed (check_topology finds no
// T1 to T3 defect), as every Euler operator leaves it.
inline std::optional<MefResult> mef(Body& b, LoopId loop, CoedgeId a, CoedgeId z) {
  if (!in_range(b, loop) || !at(b, loop).alive || !in_range(b, at(b, loop).face))
    return std::nullopt;
  const Loop lp = at(b, loop);
  if (a.valid() != z.valid())
    return std::nullopt;
  if (a.valid()) {
    if (!lp.first.valid() || !in_range(b, a) || !at(b, a).alive || at(b, a).loop != loop ||
        !in_range(b, z) || !at(b, z).alive || at(b, z).loop != loop)
      return std::nullopt;
  } else if (lp.first.valid() || !in_range(b, lp.vertex)) {
    return std::nullopt;
  }

  // Everything read out of a record has to be read before the appends below, any of which may
  // reallocate that record's array.
  const Face old_face = at(b, lp.face);
  const CoedgeId an = a.valid() ? at(b, a).next : CoedgeId{};
  const CoedgeId zn = z.valid() ? at(b, z).next : CoedgeId{};
  const VertexId va = a.valid() ? end(b, a) : lp.vertex;
  const VertexId vz = z.valid() ? end(b, z) : lp.vertex;
  const double tol = b.tol;

  // The handles the five new records will get, needed to link them before they exist.
  const EdgeId edge = make_handle<EdgeTag>(b.edges.size());
  const CoedgeId n1 = make_handle<CoedgeTag>(b.coedges.size());
  const CoedgeId n2 = make_handle<CoedgeTag>(b.coedges.size() + 1);
  const FaceId face = make_handle<FaceTag>(b.faces.size());
  const LoopId new_loop = make_handle<LoopTag>(b.loops.size());

  // The two new coedges' neighbours, by case; both records are appended already complete.
  CoedgeId n1_next = n1, n1_prev = n1, n2_next = n2, n2_prev = n2;
  if (!a.valid()) {
    // Both rings are one coedge long.
  } else if (a == z) {
    n1_prev = a;
    n1_next = an;
  } else {
    n1_prev = a;
    n1_next = zn;
    n2_prev = z;
    n2_next = an;
  }

  add(b, Edge{CurveRef{}, 0.0, 0.0, va, vz, n1, tol, true});
  add(b, Coedge{edge, loop, n1_next, n1_prev, n2, false, true});
  add(b, Coedge{edge, new_loop, n2_next, n2_prev, n1, true, true});
  add(b, Face{old_face.surface, old_face.reversed, old_face.shell, new_loop, old_face.next, true});
  add(b, Loop{face, n2, VertexId{}, LoopId{}, true});

  at(b, lp.face).next = face;
  at(b, loop).first = n1;
  if (!a.valid()) {
    at(b, loop).vertex = VertexId{};
  } else if (a == z) {
    at(b, a).next = n1;
    at(b, an).prev = n1;
  } else {
    at(b, a).next = n1;
    at(b, zn).prev = n1;
    at(b, z).next = n2;
    at(b, an).prev = n2;
    for (CoedgeId c = an; c != n2; c = at(b, c).next)
      at(b, c).loop = new_loop;
  }
  return MefResult{edge, n1, n2, face, new_loop};
}

}  // namespace cad::topo
