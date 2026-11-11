// euler.hpp — the first six Euler operators, mvfs, mev, mef, semv, kemr and kfmrh: how a body is
// built one step at a time (M3).
//
// What an Euler operator is. Each one edits a body under construction and states its count change
// (ΔV, ΔE, ΔF, ΔL, ΔS, ΔG). The changes keep V − E + 2F − L − 2S + 2G at the value it already had, so
// a body that was topologically valid is valid again once the operator returns: which is why every
// primitive (box, cylinder) is built as a sequence of them, with the validity checker
// (cad/topo/validate.hpp) passing after each step. The full table, the later operators and the
// inverses are in docs/algorithms/brep-validity-and-euler.md, section "Euler operators".
//
// The six here:
//   mvfs(p)              ΔV +1, ΔF +1, ΔL +1, ΔS +1: a lump, a shell, a face and an isolated-vertex
//                                              loop at a new vertex at p — the start of every body
//   mev(loop, after, p)  ΔV +1, ΔE +1: a new vertex at p and a spur edge to it from an existing
//                                              vertex of `loop`, used by two coedges
//   mef(loop, a, z)      ΔE +1, ΔF +1, ΔL +1: a new edge from end(a) to end(z) across `loop`,
//                                              splitting the loop and its face in two
//   semv(e, p)           ΔV +1, ΔE +1: a new vertex at p in the middle of an existing edge, which
//                                              becomes two edges; the two faces on either side of e
//                                              keep their loops, one coedge longer each
//   kemr(c)              ΔE −1, ΔL +1: kill the edge of coedge c, whose two coedges lie in the same
//                                              loop, splitting that loop into two loops of the same
//                                              face
//   kfmrh(keep, kill)    ΔF −1, ΔG +1: kill the face `kill`, which has exactly one loop and lies in
//                                              `keep`'s shell, and make that loop the last loop of
//                                              `keep`, a hole
// With mvfs, mev and mef a polyhedron without holes can be built entirely: a triangle is mvfs, mev,
// mev, mef, and a tetrahedron adds one mev and two mef. semv adds the vertex a later edge starts or
// ends on — where a circle's seam meets another face, or where a slot's end meets a face edge. kemr
// gives a face a second loop — a hole, as in the cylinder of the note's worked example — and removes
// a spur. kfmrh gives the body a through hole: a prism swept down from a square in the top face ends
// on the bottom face, and kfmrh merges the prism's end face into the bottom as a hole loop, raising
// the shell's genus by one.
//
// Topology only. A new edge gets no curve (CurveKind::none with t0 = t1 = 0.0) and the face mvfs
// makes no surface (SurfaceKind::none); the mef face copies the surface reference and sense of the
// face it splits, because both halves lie on that same surface. The caller assigns the geometry
// afterwards. A new vertex or edge takes the body's tolerance b.tol.
//
// Append-only (docs/decisions/D-009). Each operator appends its new records, so creation order is
// entity order and each new record's handle is its array's size before the append; then it links
// them. Nothing here reuses a slot. `kemr` and `kfmrh` are the two operators that kill records: in
// `kemr` the edge and its two coedges keep their slots and every other field, with only `alive` set
// false; `kfmrh` appends nothing at all and kills one face the same way, keeping its fields.
//
// Failure. `mev`, `mef`, `semv`, `kemr` and `kfmrh` check their preconditions first: if one fails it
// returns std::nullopt and the body is exactly as it was, with nothing appended and no link changed.
// `mvfs` always succeeds.
//
// The reallocation hazard. `add` appends to a std::vector, so a reference handed back by `at` before
// an `add` of the same entity kind dangles once that add reallocates. The five that append copy the
// fields they need into locals before appending and call `at` again afterwards: `mev` reads the
// coedge it relinks first, `mef` reads the old face before appending the new one and the old loop
// before appending the new one, `semv` reads the edge and both of its coedges before appending
// anything and reads every link it relinks through `at` afterwards, `kemr` reads both coedges, their
// loop's face and next and both ends before appending the new loop. `kfmrh` has no such hazard: it
// appends nothing, so no record moves, and it reads and writes every record through `at`. None is
// noexcept: a vector may allocate.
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

// The entities semv made.
struct SemvResult {
  VertexId vertex;
  EdgeId edge;   // the new edge, from the new vertex to e's old v1
  CoedgeId n1;   // the new edge's coedge next to e.coedge
  CoedgeId n2;   // the new edge's coedge next to e.coedge's partner
};

// Split edge e at a new vertex V at p: e now runs from its v0 to V and a new edge E2 runs from V to
// e's old v1. Count change: ΔV +1, ΔE +1; ΔF, ΔL, ΔS and ΔG are 0.
// Preconditions, checked; if one fails, return std::nullopt and change nothing:
//   in_range(b, e) and at(b, e).alive.
// Unchecked: b has no T1 to T5 defect, so e has exactly two live coedges, partners of each other, one
// of them reversed.
// Let c1 = at(b, e).coedge, c2 = at(b, c1).partner and v1 = the old at(b, e).v1.
// Appends, in this order: vertex V, edge E2, coedge n1, coedge n2. Fields:
//   V:  point = p, tol = b.tol
//   E2: curve = CurveRef{} (none), t0 = 0.0, t1 = 0.0, v0 = V, v1 = v1, coedge = n1, tol = b.tol
//   n1: edge = E2, loop = c1's loop, reversed = c1's reversed, partner = n2
//   n2: edge = E2, loop = c2's loop, reversed = c2's reversed, partner = n1
// Then e.v1 = V. e keeps its curve, t0 and t1: topology only — the caller assigns geometry to both
// edges afterwards.
// Linking: insert n1 next to c1, then n2 next to c2. Inserting y next to x puts y on the side of x
// where the new vertex is now: a forward x runs v0 -> v1 and stops at V, so the new edge follows it;
// a reversed x runs v1 -> v0 and starts at V, so the new edge precedes it.
//   - x not reversed: nx = at(b, x).next; y.prev = x; y.next = nx; x.next = y; nx.prev = y.
//   - x reversed: pv = at(b, x).prev; y.next = x; y.prev = pv; pv.next = y; x.prev = y.
// (A ring of one coedge works too: nx == x, or pv == x.) Every coedge still meets the next one at a
// vertex: the forward use reads v0 -> V -> v1 as x, y, the reversed use v1 -> V -> v0 as y, x.
// The first insertion is finished before any link is read for the second: at a spur's tip
// (c1.next == c2, or c2.next == c1) both go into the same gap, so the second has to read the link the
// first wrote. (Either order then gives the same ring; the order is fixed so the code reads one way.)
// The reallocation hazard again: the edge and its two coedges are copied into locals before the four
// appends, and every link is read and written through `at` afterwards.
inline std::optional<SemvResult> semv(Body& b, EdgeId e, cad::math::Point3 p) {
  if (!in_range(b, e) || !at(b, e).alive)
    return std::nullopt;

  // Everything read out of a record has to be read before the appends below, any of which may
  // reallocate that record's array.
  const CoedgeId c1 = at(b, e).coedge;
  const CoedgeId c2 = at(b, c1).partner;
  const VertexId v1 = at(b, e).v1;
  const Coedge co1 = at(b, c1);
  const Coedge co2 = at(b, c2);
  const double tol = b.tol;

  const VertexId vertex = add(b, Vertex{p, tol, true});
  const CoedgeId n1 = make_handle<CoedgeTag>(b.coedges.size());
  const CoedgeId n2 = make_handle<CoedgeTag>(b.coedges.size() + 1);
  const EdgeId edge = add(b, Edge{CurveRef{}, 0.0, 0.0, vertex, v1, n1, tol, true});
  add(b, Coedge{edge, co1.loop, CoedgeId{}, CoedgeId{}, n2, co1.reversed, true});
  add(b, Coedge{edge, co2.loop, CoedgeId{}, CoedgeId{}, n1, co2.reversed, true});

  at(b, e).v1 = vertex;

  // n1 next to c1. Only the new records and e.v1 have been written so far, so c1's links are the
  // ones it had before semv.
  if (!co1.reversed) {
    const CoedgeId nx = at(b, c1).next;
    at(b, n1).prev = c1;
    at(b, n1).next = nx;
    at(b, c1).next = n1;
    at(b, nx).prev = n1;
  } else {
    const CoedgeId pv = at(b, c1).prev;
    at(b, n1).next = c1;
    at(b, n1).prev = pv;
    at(b, pv).next = n1;
    at(b, c1).prev = n1;
  }
  // n2 next to c2, with its neighbour read only now: the insertion above wrote into c2's gap when the
  // two coedges of e are each other's next or prev (the tip of a spur).
  if (!co2.reversed) {
    const CoedgeId nx = at(b, c2).next;
    at(b, n2).prev = c2;
    at(b, n2).next = nx;
    at(b, c2).next = n2;
    at(b, nx).prev = n2;
  } else {
    const CoedgeId pv = at(b, c2).prev;
    at(b, n2).next = c2;
    at(b, n2).prev = pv;
    at(b, pv).next = n2;
    at(b, c2).prev = n2;
  }
  return SemvResult{vertex, edge, n1, n2};
}

// The entity kemr made.
struct KemrResult {
  LoopId loop;  // the new loop
};

// Kill the edge of coedge c, whose partner p lies in the same loop l as c, splitting l into two loops
// of the same face: this is how a face gets a hole loop, and how a spur is removed. Count change:
// ΔE −1, ΔL +1; ΔV, ΔF, ΔS and ΔG are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   in_range(b, c); at(b, c).alive; at(b, p).loop == at(b, c).loop, where p = at(b, c).partner.
// Unchecked: b has no T1 to T5 defect, so p is a live coedge of the same edge.
// Everything below is read before the loop is appended, since that append may reallocate b.loops:
// p, l = c's loop, e = c's edge, cn = c.next, cp = c.prev, pn = p.next, pp = p.prev, f = l's face,
// ln = l's next, vc = end(b, c), vp = end(b, p).
// The two parts of l's ring once c and p are gone:
//   part A = cn ... pp (stays in l); empty when cn == p.
//   part B = pn ... cp (goes to the new loop); empty when pn == c.
// Steps, in this order:
//   1. Append one loop NL: face = f, first = (B empty ? CoedgeId{} : pn),
//      vertex = (B empty ? vp : VertexId{}), next = ln, alive = true.
//   2. l.next = NL, so the new loop joins the face's loop list right after the loop it was split off:
//      the face still lists l first, then NL, then the loops that were already after l.
//   3. Mark e, c and p dead (alive = false). No other field of the three changes: a dead record keeps
//      its links, its curve and its tolerance, and its slot is never reused or cleared (D-009).
//   4. Part A: if empty, l.first = CoedgeId{} and l.vertex = vc, making l the isolated-vertex loop at
//      the end of c. Otherwise l.first = cn, cn.prev = pp, pp.next = cn.
//      l.first is reset either way, because it may name c or p, both of which are now dead.
//   5. Part B: if not empty, pn.prev = cp, cp.next = pn, and walk the ring from pn to cp (following
//      next) setting each coedge's loop to NL. If it is empty, NL is the isolated-vertex loop of
//      step 1, at the end of p.
// A part is empty when the killed edge is a spur at that end of the ring (c.next == p, or
// p.next == c): the loop then holds no coedge and holds the far end of the spur instead.
// Return KemrResult{NL}.
inline std::optional<KemrResult> kemr(Body& b, CoedgeId c) {
  if (!in_range(b, c) || !at(b, c).alive)
    return std::nullopt;
  const Coedge co = at(b, c);
  const CoedgeId p = co.partner;
  if (at(b, p).loop != co.loop)
    return std::nullopt;

  // Everything read out of a record has to be read before the loop is appended below, which may
  // reallocate b.loops.
  const LoopId loop = co.loop;
  const EdgeId edge = co.edge;
  const CoedgeId cn = co.next;
  const CoedgeId cp = co.prev;
  const Coedge po = at(b, p);
  const CoedgeId pn = po.next;
  const CoedgeId pp = po.prev;
  const FaceId face = at(b, loop).face;
  const LoopId loop_next = at(b, loop).next;
  const VertexId vc = end(b, c);
  const VertexId vp = end(b, p);

  const bool part_a_empty = (cn == p);
  const bool part_b_empty = (pn == c);
  const LoopId new_loop = add(b, Loop{face, part_b_empty ? CoedgeId{} : pn,
                                      part_b_empty ? vp : VertexId{}, loop_next, true});

  at(b, loop).next = new_loop;
  at(b, edge).alive = false;
  at(b, c).alive = false;
  at(b, p).alive = false;

  if (part_a_empty) {
    at(b, loop).first = CoedgeId{};
    at(b, loop).vertex = vc;
  } else {
    at(b, loop).first = cn;
    at(b, cn).prev = pp;
    at(b, pp).next = cn;
  }
  if (!part_b_empty) {
    at(b, pn).prev = cp;
    at(b, cp).next = pn;
    for (CoedgeId x = pn;; x = at(b, x).next) {
      at(b, x).loop = new_loop;
      if (x == cp)
        break;
    }
  }
  return KemrResult{new_loop};
}

// The loop kfmrh moved.
struct KfmrhResult {
  LoopId loop;  // the killed face's loop, now a loop of keep
};

// Kill face `kill`, which has exactly one loop l, and move l to another face of the same shell,
// `keep`, where it becomes a hole loop: this is the step that gives a body a through hole, when the
// end face of a prism is merged into the face the prism landed on. Count change: ΔF −1, ΔG +1; ΔV,
// ΔE, ΔL and ΔS are 0. The genus of the shell rises by one, so its V − E + 2F − L drops by 2
// (check_topology's T8 allows any even value at most 2).
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   in_range(b, keep); at(b, keep).alive; in_range(b, kill); at(b, kill).alive; keep != kill;
//   at(b, kill).shell == at(b, keep).shell; l = at(b, kill).first_loop is valid; at(b, l).next is
//   not valid (kill has exactly one loop).
// Unchecked: b has no T1 to T6 defect, so the face and loop lists end where they should and l names a
// loop of b.
// Steps, in this order, with s = at(b, kill).shell:
//   1. Take kill out of s's face list: if at(b, s).first_face == kill, s.first_face = kill.next;
//      otherwise walk the list from s.first_face to the face f with f.next == kill and set
//      f.next = kill.next.
//   2. Mark kill dead (alive = false). No other field of kill changes (D-009: dead records keep their
//      fields, so kill.first_loop still names l and kill.next is unchanged).
//   3. l.face = keep. If keep has no loops (keep.first_loop not valid), keep.first_loop = l;
//      otherwise walk keep's loop list to its last loop x (x.next not valid) and set x.next = l.
//      l.next is already not valid (it was kill's only loop).
// l goes at the end of keep's list because it is a hole: the loops already there, the outer one
// first, keep their places. No coedge changes: a coedge reaches its face through its loop, and l is
// the same loop with the same coedges.
// Nothing is appended, so no reference is invalidated by a reallocation; every record is read and
// written through `at`.
// Return KfmrhResult{l}.
inline std::optional<KfmrhResult> kfmrh(Body& b, FaceId keep, FaceId kill) {
  if (!in_range(b, keep) || !at(b, keep).alive)
    return std::nullopt;
  if (!in_range(b, kill) || !at(b, kill).alive)
    return std::nullopt;
  if (keep == kill)
    return std::nullopt;
  const ShellId s = at(b, kill).shell;
  if (s != at(b, keep).shell)
    return std::nullopt;
  const LoopId l = at(b, kill).first_loop;
  if (!l.valid() || at(b, l).next.valid())
    return std::nullopt;

  const FaceId kill_next = at(b, kill).next;
  if (at(b, s).first_face == kill) {
    at(b, s).first_face = kill_next;
  } else {
    for (FaceId f = at(b, s).first_face;; f = at(b, f).next) {
      if (at(b, f).next == kill) {
        at(b, f).next = kill_next;
        break;
      }
    }
  }
  at(b, kill).alive = false;

  at(b, l).face = keep;
  if (!at(b, keep).first_loop.valid()) {
    at(b, keep).first_loop = l;
  } else {
    LoopId x = at(b, keep).first_loop;
    while (at(b, x).next.valid())
      x = at(b, x).next;
    at(b, x).next = l;
  }
  return KfmrhResult{l};
}

}  // namespace cad::topo
