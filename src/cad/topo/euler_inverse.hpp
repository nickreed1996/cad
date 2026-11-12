// euler_inverse.hpp — the inverse Euler operators: each one undoes a single operator of
// cad/topo/euler.hpp, for an operation that tries a construction step and backs out of it, and for
// the history/undo machinery later. The full list of inverses is in
// docs/algorithms/brep-validity-and-euler.md, section "Euler operators"; all six of them are here:
// kev, kef, jekv, mfkrh, mekr and kvfs.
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
// kef (kill edge and face) removes an edge that separates two faces plus the face on its partner
// coedge's side, merging that face's loop into the loop on the other side. Count change: ΔE −1,
// ΔF −1, ΔL −1; ΔV, ΔS and ΔG are 0, so a body that was topologically valid is valid again once kef
// returns.
//
// Why the face that dies is p's. For an edge mef made, e.coedge is mef's n1, which mef leaves in the
// old loop, so p is n2, the coedge of the new loop of the new face: p's face dies, c's lives.
//
// Why fc != fp is required. An edge with the same face on both sides is a spur or a bridge, which kev
// or kemr removes, and merging a loop into itself is not a face merge.
//
// Why fp must have exactly one loop. Its other loops would have to move to fc; that is not needed
// yet.
//
// The merged ring. It reads cp, pn, ..., pp, cn, ..., cp: c's ring with c dropped and p's ring with p
// dropped, joined at both ends. When c is alone in its ring its side contributes nothing, and the
// same for p alone; then only the other ring loses its one coedge.
//
// Why p's ring is relabelled before the relink. The walk has to stop at p, and after the relink the
// merged ring no longer ends there.
//
// The loop's `first`. It names a coedge of the loop, and c is now dead, so where it names c it moves
// to cn — the coedge that followed c, alive and in this loop — or to pn when c is alone, the coedge
// after p that c's ring just joined. When the two rings are c and p alone the merged loop holds no
// live coedge, so it becomes an isolated-vertex loop again: `first` invalid and `vertex` the vertex c
// starts at, which is what it held before mef gave it the two coedges. Where `first` names any other
// coedge it stays.
//
// After mef, kef does not put the old loop's `first` back where it was before mef: mef does not
// record that value, so it ends up on the successor of the killed coedge, still a coedge of the same
// ring.
//
// The face list. fp leaves its shell's list of faces along the same `next` chain that built it,
// whether or not fp was the head of that list.
//
// jekv (join edges and kill vertex) joins edge kill onto the end of edge keep and kills the vertex V
// where keep's v1 and kill's v0 meet: the inverse of semv, and how a boolean merges the collinear
// edges it leaves split. Count change: ΔV −1, ΔE −1; ΔF, ΔL, ΔS and ΔG are 0, so a body that was
// topologically valid is valid again once jekv returns.
//
// Why V must have exactly two live edge ends. Any other live edge at V would keep a handle to a
// vertex that is now dead. A closed keep or kill makes V its own other end, so it contributes two
// ends on its own and the count is above two: such an edge is never joined at V.
//
// Why keep != kill. A closed edge alone meets itself end to start at V, and its two ends are exactly
// the two the count allows, so the case has to be ruled out by name.
//
// Why the two unlinks are all the relinking needed. V has no other edge, so each ring passes V as
// one coedge of keep next to one coedge of kill: keep's forward coedge then kill's forward coedge, or
// kill's reversed coedge then keep's reversed coedge. Taking kill's coedge out puts keep's coedge
// directly next to the coedge that met kill at its other end, and step 1 moved keep's end there, so
// each ring is correct again. When the two coedges follow each other in one ring (semv on a spur),
// the second unlink reads the links the first wrote, which is the order the code does them in.
//
// The loop's `first`. It names a coedge of the loop, and both of the killed coedges are now dead, so
// where it names one it moves to that coedge's successor — alive, in the same loop, and where the
// killed coedge was. semv never points a loop at its new coedges, so after semv then jekv `first` is
// exactly what it was before the semv; a caller who did point it at one of them gets the successor.
//
// keep's geometry. It keeps its curve, t0 and t1: topology only, the caller gives keep its geometry
// afterwards, as with semv.
//
// mfkrh (make face and kill ring hole) takes a hole loop l out of the face f it belongs to and makes
// it the only loop of a new face g in f's shell: the inverse of kfmrh, and the step that caps a
// through hole, the ring at the end of the hole becoming the boundary of the new end face. Count
// change: ΔF +1, ΔG −1; ΔV, ΔE, ΔL and ΔS are 0, so the shell's V − E + 2F − L rises by 2.
//
// Why l must not be f's outer loop. l's successors in f's list would stay behind with no outer loop
// to bound them: the face would keep a hole and lose its boundary. A hole loop is not first in the
// list, so the outer loop is what f keeps, and if l was f's only hole, f is left with one loop again.
//
// The new face's surface and `reversed`. g is made with no surface (`kind none`) and not reversed:
// which surface caps the hole is geometry, and the caller gives it afterwards, as with the edge mef
// adds. `reversed` is false whatever f's is: g's normal is its own to choose.
//
// Why g goes at the end of the shell's face list. kfmrh does not record where the face it killed had
// been in that list, and entity order is creation order (D-004), so there is no other place to put
// it. The list holds f throughout, so the walk to its end has somewhere to stop.
//
// Round trip. After kfmrh(b, keep, kill) returns r, mfkrh(b, r.loop) gives back the body before the
// kfmrh with g standing in for kill: the same live vertices, edges, coedges and loops with the same
// links, keep's loop list as it was, and r.loop the only loop of g. What differs is where kill was:
// kill stays dead, r.loop's `face` is g instead of kill, g has no surface and is not reversed, and g
// sits at the end of the face list, so the face before kill now points past it and the last face
// points at g.
//
// Why the genus decides whether the result is valid. mfkrh lowers the shell's genus by one, so it is
// valid only when that genus was at least 1 — which is what it takes to close a through hole, and
// what kfmrh leaves. On a shell of genus 0 the result has V − E + 2F − L = 4 and fails
// check_topology's Euler test: a ring that is not a through hole needs a new shell, not mfkrh.
//
// mekr (make edge and kill ring) makes a new edge from end(a) in loop keep to end(z) in loop kill,
// two loops of one face, and merges kill's ring into keep's, so kill dies: the inverse of kemr, and
// the topological form of a bridge — an edge from the outer loop to a hole. Count change: ΔE +1,
// ΔL −1; ΔV, ΔF, ΔS and ΔG are 0.
//
// Why kill must not be the face's outer loop. kill is taken out of f's list of loops, and the outer
// loop is what bounds the face, so the outer loop stays, and stays first. The walk that takes kill
// out starts at first_loop, and kill is never that loop.
//
// The two isolated-vertex loops. Either loop can hold a single vertex and no coedge, and then its
// end is passed as an invalid coedge (a for keep, z for kill). keep's ring after mekr reads
// a, n1, zn, ..., z, n2, an, ... when both loops have coedges; n1, zn, ..., z, n2 when only keep
// held a vertex; a, n1, n2, an, ... when only kill did; n1, n2 alone when both did.
//
// Why the new coedges link as they do. Every coedge still meets the next at a vertex: end(a) = va is
// n1's start, n1 ends at vz which is end(z) and the start of zn, and n2 runs back from vz to va to
// meet an, the coedge that used to follow a.
//
// Round trip. kemr(b, n2) on what mekr made splits it again: an ... a stays in keep, zn ... z goes
// to a new loop, and the new loop goes right after keep. Where a or z was invalid the
// isolated-vertex loop comes back in place of that part.
//
// kvfs (kill vertex, face and shell) takes the lump l out of the body's lump list and kills it with
// the one shell, one face, one isolated-vertex loop and one vertex that lump holds: the inverse of
// mvfs, and the last of the six inverses. Count change: ΔV −1, ΔF −1, ΔL −1, ΔS −1; ΔE and ΔG are 0.
// V − E + 2F − L − 2S + 2G then changes by −1 + 2(−1) − (−1) − 2(−1) = 0, so the count identity is
// unchanged and a body that was topologically valid is valid again once kvfs returns.
//
// Why the lump must hold exactly what mvfs made. kvfs kills one shell, one face, one loop and one
// vertex and nothing else, so a lump with a second shell, face or loop, or with a loop that has
// coedges, would leave those records and everything below them pointing at a dead lump. Removing
// such a lump is a job for a later operation that kills a whole region, not for an Euler operator.
//
// The lump-list unlink. l leaves the list along the same `next` chain mvfs built it with, whether or
// not l was the head: where l is b.first_lump the head moves to at(b, l).next, which is why the head
// of the body's single lump goes invalid again. A lump is named by the list and by the `lump` field of
// its shells; l's only shell s dies with it, so no live record is left naming l.
//
// Append-only (docs/decisions/D-009). A killed record keeps its slot and every field but `alive`, and
// slots are never reused. kev sets alive = false on the edge, its two coedges and the tip, and changes
// no other field of those four. kef sets alive = false on the edge, its two coedges, the killed face
// and the killed loop, and changes no other field of those five. jekv sets alive = false on kill, its
// two coedges and V, and changes no other field of those four; the relinking of step 2 can write a
// link of kill's second coedge while unlinking the first, before that coedge dies. mfkrh kills
// nothing: no record loses `alive`, and the only fields of records that existed before it are the two
// links that move l (the `next` of its predecessor in f's list, and l's own `next`), l's `face`, and
// the `next` of the last face of s. mekr kills only kill: it sets alive = false on that one record and
// changes no other field of it. kvfs sets alive = false on the lump, shell, face, loop and vertex, and
// changes no other field of those five; the only field of any other record it writes is the `next` of
// the lump before l in the body's lump list, or b.first_lump itself.
//
// Four of the six operators append nothing, so no record moves and nothing is allocated: there is
// no reallocation hazard, and every record is read and written through `at`. mfkrh appends exactly
// one face, and does so before the shell's face list is walked; it keeps no reference into b.faces
// across the append, so the reallocation it may cause invalidates nothing. mekr appends an edge and
// two coedges, reading a's and z's links and the two end vertices before the appends and every record
// after them through `at`, so the reallocation they may cause invalidates nothing.
// Complexity: kev O(1), kef O(length of p's ring + length of the shell's face list), jekv O(edges of
// b) for the count of V's edge ends and O(1) for the rest, mfkrh O(loops of f + faces of s),
// mekr O(length of kill's ring + loops of f), kvfs O(lumps of b) for the walk to l's predecessor and
// O(1) for the rest.
//
// Thread safety: all six operators write b. No other access to b may overlap the call.
//
// Precondition: b has no topological defect (check_topology is empty), so the edges, coedges, loops,
// faces, shells, lumps and vertices they name are all in range.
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

// The entities kef touched.
struct KefResult {
  FaceId face;       // the face killed: the one p's loop belongs to
  FaceId kept;       // the face c's loop belongs to, still alive
  LoopId loop;       // the loop killed (p's loop)
  LoopId kept_loop;  // c's loop, which now holds the merged ring
};

// Kill edge e and the face on its partner coedge's side, merging the two loops: the inverse of mef.
// Count change: ΔE −1, ΔF −1, ΔL −1; ΔV, ΔS and ΔG are 0.
// With c = at(b, e).coedge, p = at(b, c).partner, lc = at(b, c).loop, lp = at(b, p).loop,
// fc = at(b, lc).face, fp = at(b, lp).face.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, e) and at(b, e).alive;
//   2. fc != fp (an edge with one face on both sides is a bridge or a spur: kemr or kev, not kef);
//   3. fp has exactly one loop: at(b, fp).first_loop == lp and at(b, lp).next is invalid.
// Read before any change: cp = at(b, c).prev, cn = at(b, c).next, pp = at(b, p).prev,
// pn = at(b, p).next.
// Steps:
//   1. Walk p's ring from pn along next until reaching p (p itself excluded), setting each coedge's
//      loop to lc. (Before any relinking; nothing when p is alone, pn == p.)
//   2. Relink, by case:
//      - c alone and p alone (cn == c and pn == p): at(b, lc).first = CoedgeId{} and
//        at(b, lc).vertex = start(b, c) (an isolated-vertex loop again).
//      - p alone only: at(b, cp).next = cn; at(b, cn).prev = cp; if at(b, lc).first == c, it
//        becomes cn.
//      - c alone only: at(b, pp).next = pn; at(b, pn).prev = pp; at(b, lc).first = pn.
//      - neither alone: at(b, cp).next = pn; at(b, pn).prev = cp; at(b, pp).next = cn;
//        at(b, cn).prev = pp; if at(b, lc).first == c, it becomes cn.
//   3. Take fp out of its shell's face list: s = at(b, fp).shell; if at(b, s).first_face == fp,
//      at(b, s).first_face = at(b, fp).next; otherwise walk from at(b, s).first_face along next to
//      the face f with at(b, f).next == fp and set at(b, f).next = at(b, fp).next.
//   4. Set alive = false on e, c, p, fp and lp. No other field of those five changes (D-009).
//   Nothing is appended. Return KefResult{fp, fc, lp, lc}.
// After mef(b, loop, a, z) returns r, kef(b, r.edge) kills r.face and r.loop and restores every
// field mef changed except the old loop's `first`: mef set it to n1, and kef moves it to n1's
// successor (zn, or an when a == z), a coedge of the same ring; where it was before mef is not
// recorded anywhere. For mef on an isolated-vertex loop the body is restored exactly.
// Precondition: b has no topological defect (check_topology is empty).
inline std::optional<KefResult> kef(Body& b, EdgeId e) {
  if (!in_range(b, e) || !at(b, e).alive)
    return std::nullopt;
  const CoedgeId c = at(b, e).coedge;
  const CoedgeId p = at(b, c).partner;
  const LoopId lc = at(b, c).loop;
  const LoopId lp = at(b, p).loop;
  const FaceId fc = at(b, lc).face;
  const FaceId fp = at(b, lp).face;
  if (fc == fp)
    return std::nullopt;
  if (at(b, fp).first_loop != lp || at(b, lp).next.valid())
    return std::nullopt;

  const CoedgeId cp = at(b, c).prev;
  const CoedgeId cn = at(b, c).next;
  const CoedgeId pp = at(b, p).prev;
  const CoedgeId pn = at(b, p).next;
  const VertexId kept = start(b, c);

  // p's ring moves to lc while the ring still ends at p.
  for (CoedgeId x = pn; x != p; x = at(b, x).next)
    at(b, x).loop = lc;

  // The merged ring reads cp, pn, ..., pp, cn, ..., cp; a coedge alone in its ring contributes
  // nothing to it.
  const bool c_alone = (cn == c);
  const bool p_alone = (pn == p);
  if (c_alone && p_alone) {
    at(b, lc).first = CoedgeId{};
    at(b, lc).vertex = kept;
  } else if (p_alone) {
    at(b, cp).next = cn;
    at(b, cn).prev = cp;
    if (at(b, lc).first == c)
      at(b, lc).first = cn;
  } else if (c_alone) {
    at(b, pp).next = pn;
    at(b, pn).prev = pp;
    at(b, lc).first = pn;
  } else {
    at(b, cp).next = pn;
    at(b, pn).prev = cp;
    at(b, pp).next = cn;
    at(b, cn).prev = pp;
    if (at(b, lc).first == c)
      at(b, lc).first = cn;
  }

  // fp leaves the face list of its shell.
  const ShellId s = at(b, fp).shell;
  if (at(b, s).first_face == fp) {
    at(b, s).first_face = at(b, fp).next;
  } else {
    for (FaceId f = at(b, s).first_face; f.valid(); f = at(b, f).next) {
      if (at(b, f).next != fp)
        continue;
      at(b, f).next = at(b, fp).next;
      break;
    }
  }

  at(b, e).alive = false;
  at(b, c).alive = false;
  at(b, p).alive = false;
  at(b, fp).alive = false;
  at(b, lp).alive = false;
  return KefResult{fp, fc, lp, lc};
}

// The entities jekv killed.
struct JekvResult {
  VertexId vertex;  // the vertex killed: where keep ended and kill started
  EdgeId edge;      // the edge killed (kill)
};

// Join edge kill onto the end of edge keep and kill the vertex between them: the inverse of semv.
// Count change: ΔV −1, ΔE −1; ΔF, ΔL, ΔS and ΔG are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, keep), at(b, keep).alive, in_range(b, kill), at(b, kill).alive;
//   2. keep != kill;
//   3. at(b, keep).v1 == at(b, kill).v0; call that vertex V;
//   4. V is the end of exactly two live edge ends: count, over every live edge x of b in index
//      order, 1 if x.v0 == V and 1 more if x.v1 == V (a closed edge, v0 == v1 == V, counts 2);
//      the count must be 2 (keep's v1 and kill's v0, nothing else).
// Steps:
//   1. at(b, keep).v1 = at(b, kill).v1. keep keeps its curve, t0 and t1: topology only, the caller
//      gives keep its geometry afterwards (as with semv).
//   2. For y = at(b, kill).coedge, then y = its partner (in that order; the second is read after the
//      first is unlinked):
//        p = at(b, y).prev; n = at(b, y).next; l = at(b, y).loop
//        at(b, p).next = n; at(b, n).prev = p
//        if at(b, l).first == y: at(b, l).first = n
//   3. Set alive = false on kill, its two coedges and V. Step 3 changes no other field of those four
//      (D-009). (Step 2 may already have written a link of the second coedge: when the two follow
//      each other in one ring, unlinking the first sets the second's prev or next.) Nothing is
//      appended.
//   Return JekvResult{V, kill}.
// After semv(b, e, p) returns r, jekv(b, e, r.edge) kills r.vertex, r.edge, r.n1 and r.n2 and
// restores every field semv changed, so every record that existed before semv is exactly as it was.
// Why the unlink is enough: V has no other edge, so in every ring the coedge before a kill coedge
// ends at V and the one after it starts at kill's other end — which is where keep now ends. When the
// two coedges of kill follow each other in one ring (semv on a spur), the second unlink reads the
// links the first wrote.
// Precondition: b has no topological defect (check_topology is empty).
// Complexity O(E) for the count in precondition 4; the rest is O(1).
inline std::optional<JekvResult> jekv(Body& b, EdgeId keep, EdgeId kill) {
  if (!in_range(b, keep) || !at(b, keep).alive || !in_range(b, kill) || !at(b, kill).alive)
    return std::nullopt;
  if (keep == kill)
    return std::nullopt;
  const VertexId v = at(b, keep).v1;
  if (v != at(b, kill).v0)
    return std::nullopt;

  // V must be the end of exactly two live edge ends: keep's and kill's. A closed edge counts 2.
  int ends = 0;
  for (const Edge& x : b.edges) {
    if (!x.alive)
      continue;
    ends += (x.v0 == v) ? 1 : 0;
    ends += (x.v1 == v) ? 1 : 0;
  }
  if (ends != 2)
    return std::nullopt;

  at(b, keep).v1 = at(b, kill).v1;

  // Unlink the two coedges of kill, the second read after the first is out of the ring: at a spur the
  // two follow each other, and the first unlink rewrote one of the second's links.
  const CoedgeId c = at(b, kill).coedge;
  for (int i = 0; i < 2; ++i) {
    const CoedgeId y = (i == 0) ? c : at(b, c).partner;
    const CoedgeId pv = at(b, y).prev;
    const CoedgeId nx = at(b, y).next;
    const LoopId l = at(b, y).loop;
    at(b, pv).next = nx;
    at(b, nx).prev = pv;
    if (at(b, l).first == y)
      at(b, l).first = nx;
  }

  at(b, kill).alive = false;
  at(b, c).alive = false;
  at(b, at(b, c).partner).alive = false;
  at(b, v).alive = false;
  return JekvResult{v, kill};
}

// The entity mfkrh made.
struct MfkrhResult {
  FaceId face;  // the new face, whose only loop is the hole loop
};

// Take hole loop l out of its face f and make it the only loop of a new face in f's shell: the
// inverse of kfmrh. Count change: ΔF +1, ΔG −1; ΔV, ΔE, ΔL and ΔS are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, l) and at(b, l).alive;
//   2. with f = at(b, l).face: at(b, f).first_loop != l (l is a hole loop, not f's outer loop).
// Steps, in this order, with s = at(b, f).shell:
//   1. Take l out of f's loop list: walk from at(b, f).first_loop along next to the loop x with
//      at(b, x).next == l, and set at(b, x).next = at(b, l).next.
//   2. at(b, l).next = LoopId{} (l is now a loop list of its own).
//   3. g = add(b, Face{SurfaceRef{}, false, s, l, FaceId{}, true}): no surface yet, not reversed,
//      in shell s, l as its only loop, the end of the face list. Geometry is the caller's job.
//   4. at(b, l).face = g.
//   5. Put g at the end of s's face list: walk from at(b, s).first_face along next to the face y
//      whose next is not valid (y != g; the list holds f at least), and set at(b, y).next = g.
//   Return MfkrhResult{g}.
// No coedge changes: a coedge reaches its face through its loop. The new face goes at the end of
// the face list because kfmrh did not record where the face it killed had been. After kfmrh(b, keep,
// kill) returns r, mfkrh(b, r.loop) gives back a body equal to the one before kfmrh, except that the
// killed face stays dead and a new face takes its place at the end of the list.
// Topological validity afterwards is the caller's to ensure: the shell's V − E + 2F − L rises by 2,
// so it must have been at most 0 (genus at least 1, as after kfmrh); on a shell of genus 0 the
// result fails check_topology's Euler test (a ring that is not a through hole needs a new shell).
// Precondition: b has no topological defect (check_topology is empty).
// Complexity O(loops of f + faces of s). Appends one face; read and write records through `at`
// after the append (the reallocation hazard).
inline std::optional<MfkrhResult> mfkrh(Body& b, LoopId l) {
  if (!in_range(b, l) || !at(b, l).alive)
    return std::nullopt;
  const FaceId f = at(b, l).face;
  if (at(b, f).first_loop == l)
    return std::nullopt;
  const ShellId s = at(b, f).shell;

  // l leaves f's loop list, and becomes a list of its own before the new face points at it.
  for (LoopId x = at(b, f).first_loop; x.valid(); x = at(b, x).next) {
    if (at(b, x).next != l)
      continue;
    at(b, x).next = at(b, l).next;
    break;
  }
  at(b, l).next = LoopId{};

  // The append may move b.faces; nothing above or below keeps a reference into it, every record is
  // reached through `at`.
  const FaceId g = add(b, Face{SurfaceRef{}, false, s, l, FaceId{}, true});
  at(b, l).face = g;

  FaceId y = at(b, s).first_face;
  while (at(b, y).next.valid())
    y = at(b, y).next;
  at(b, y).next = g;
  return MfkrhResult{g};
}

// The entities mekr made.
struct MekrResult {
  EdgeId edge;  // the new edge, from va to vz
  CoedgeId n1;  // forward, after a
  CoedgeId n2;  // reversed, after z
};

// Make a new edge from end(a) in loop keep to end(z) in loop kill, two loops of the same face, and
// merge kill's ring into keep's; kill dies. The inverse of kemr. Count change: ΔE +1, ΔL −1; ΔV, ΔF,
// ΔS and ΔG are 0.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, keep), at(b, keep).alive, in_range(b, kill), at(b, kill).alive, keep != kill;
//   2. with f = at(b, keep).face: at(b, kill).face == f, and at(b, f).first_loop != kill (kill is
//      never the face's outer loop, so the outer loop stays first);
//   3. a valid: in_range(b, a), at(b, a).alive and at(b, a).loop == keep;
//      a invalid: keep is an isolated-vertex loop (at(b, keep).first invalid) and
//      in_range(b, at(b, keep).vertex);
//   4. the same for z and kill.
// Let va = (a valid ? end(b, a) : keep.vertex), vz = (z valid ? end(b, z) : kill.vertex),
// an = the old at(b, a).next and zn = the old at(b, z).next (when valid), all read before any change.
// Appends, in this order: edge E, coedge n1, coedge n2 (handles from make_handle of the array sizes,
// as in mef, so the coedges can name each other). Fields:
//   E:  curve = CurveRef{}, t0 = 0.0, t1 = 0.0, v0 = va, v1 = vz, coedge = n1, tol = b.tol
//   n1: edge = E, loop = keep, next = (z valid ? zn : n2), prev = (a valid ? a : n2),
//       partner = n2, reversed = false
//   n2: edge = E, loop = keep, next = (a valid ? an : n1), prev = (z valid ? z : n1),
//       partner = n1, reversed = true
// Then, in this order:
//   1. a valid: at(b, a).next = n1, then at(b, an).prev = n2.
//   2. z valid: at(b, z).next = n2, then at(b, zn).prev = n1; then walk from zn along next up to and
//      including z, setting each coedge's loop to keep (kill's whole ring moves to keep).
//   3. at(b, keep).first = n1 and at(b, keep).vertex = VertexId{}.
//   4. Take kill out of f's loop list: walk from at(b, f).first_loop along next to the loop x with
//      at(b, x).next == kill, and set at(b, x).next = at(b, kill).next.
//   5. at(b, kill).alive = false; no other field of kill changes (D-009).
//   Return MekrResult{E, n1, n2}.
// keep's ring then reads a, n1, zn, ..., z, n2, an, ..., back to a (n1, n2 alone when both loops held
// only a vertex; n1, zn, ..., z, n2 when only keep did; a, n1, n2, an, ... when only kill did).
// Round trip: kemr(b, n2) splits it again: part A = an ... a stays in keep, part B = zn ... z goes
// to a new loop (or the isolated-vertex loops come back), and the new loop goes right after keep.
// Precondition: b has no topological defect (check_topology is empty).
// Complexity O(length of kill's ring + loops of f). Appends three records; read and write records
// through `at` after the appends (the reallocation hazard), with everything needed read before.
inline std::optional<MekrResult> mekr(Body& b, LoopId keep, CoedgeId a, LoopId kill, CoedgeId z) {
  if (!in_range(b, keep) || !at(b, keep).alive || !in_range(b, kill) || !at(b, kill).alive ||
      keep == kill)
    return std::nullopt;
  const FaceId f = at(b, keep).face;
  if (at(b, kill).face != f || at(b, f).first_loop == kill)
    return std::nullopt;
  if (a.valid()) {
    if (!in_range(b, a) || !at(b, a).alive || at(b, a).loop != keep)
      return std::nullopt;
  } else if (at(b, keep).first.valid() || !in_range(b, at(b, keep).vertex)) {
    return std::nullopt;
  }
  if (z.valid()) {
    if (!in_range(b, z) || !at(b, z).alive || at(b, z).loop != kill)
      return std::nullopt;
  } else if (at(b, kill).first.valid() || !in_range(b, at(b, kill).vertex)) {
    return std::nullopt;
  }

  // Everything read out of a record has to be read before the appends below, any of which may
  // reallocate that record's array.
  const CoedgeId an = a.valid() ? at(b, a).next : CoedgeId{};
  const CoedgeId zn = z.valid() ? at(b, z).next : CoedgeId{};
  const VertexId va = a.valid() ? end(b, a) : at(b, keep).vertex;
  const VertexId vz = z.valid() ? end(b, z) : at(b, kill).vertex;
  const double tol = b.tol;

  // The handles the three new records will get, needed to link the two coedges to each other before
  // they exist.
  const EdgeId edge = make_handle<EdgeTag>(b.edges.size());
  const CoedgeId n1 = make_handle<CoedgeTag>(b.coedges.size());
  const CoedgeId n2 = make_handle<CoedgeTag>(b.coedges.size() + 1);
  const bool a_on = a.valid();
  const bool z_on = z.valid();

  add(b, Edge{CurveRef{}, 0.0, 0.0, va, vz, n1, tol, true});
  add(b, Coedge{edge, keep, z_on ? zn : n2, a_on ? a : n2, n2, false, true});
  add(b, Coedge{edge, keep, a_on ? an : n1, z_on ? z : n1, n1, true, true});

  if (a_on) {
    at(b, a).next = n1;
    at(b, an).prev = n2;
  }
  if (z_on) {
    at(b, z).next = n2;
    at(b, zn).prev = n1;
    // kill's whole ring moves to keep. The walk stops at z, so it never follows the `next` the step
    // above just rewrote.
    for (CoedgeId c = zn;; c = at(b, c).next) {
      at(b, c).loop = keep;
      if (c == z)
        break;
    }
  }
  at(b, keep).first = n1;
  at(b, keep).vertex = VertexId{};

  // kill leaves f's loop list. It is not the head (precondition 2), so the walk has a start.
  for (LoopId x = at(b, f).first_loop; x.valid(); x = at(b, x).next) {
    if (at(b, x).next != kill)
      continue;
    at(b, x).next = at(b, kill).next;
    break;
  }
  at(b, kill).alive = false;
  return MekrResult{edge, n1, n2};
}

// The entities kvfs killed with the lump.
struct KvfsResult {
  ShellId shell;
  FaceId face;
  LoopId loop;
  VertexId vertex;
};

// Kill lump l and the one shell, one face, one isolated-vertex loop and one vertex it holds: the
// inverse of mvfs. Count change: ΔV −1, ΔF −1, ΔL −1, ΔS −1; ΔE and ΔG are 0. V − E + 2F − L − 2S +
// 2G changes by −1 + 2(−1) − (−1) − 2(−1) = 0, so the count identity holds and a body that was
// topologically valid is valid again once kvfs returns.
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. in_range(b, l) and at(b, l).alive;
//   2. s = at(b, l).first_shell is valid and at(b, s).next is not (one shell, no voids);
//   3. f = at(b, s).first_face is valid and at(b, f).next is not (one face);
//   4. o = at(b, f).first_loop is valid and at(b, o).next is not (one loop);
//   5. at(b, o).first is not valid and v = at(b, o).vertex is valid (an isolated-vertex loop: no
//      edge).
// Steps, in this order:
//   1. Take l out of the body's lump list: if b.first_lump == l, set b.first_lump = at(b, l).next;
//      otherwise walk from b.first_lump along next to the lump x with at(b, x).next == l, and set
//      at(b, x).next = at(b, l).next.
//   2. Set alive = false on l, s, f, o and v. No other field of those five records changes (D-009).
//   Return KvfsResult{s, f, o, v}.
// Nothing is appended. After mvfs(b, p) returns r, kvfs(b, r.lump) leaves every record that existed
// before mvfs exactly as it was (b.first_lump too), and the five records mvfs appended dead.
// Precondition: b has no topological defect (check_topology is empty), so the handles followed above
// are in range.
// Complexity O(lumps of b) for the walk; O(1) for the rest.
inline std::optional<KvfsResult> kvfs(Body& b, LumpId l) {
  if (!in_range(b, l) || !at(b, l).alive)
    return std::nullopt;
  const ShellId s = at(b, l).first_shell;
  if (!s.valid() || at(b, s).next.valid())
    return std::nullopt;
  const FaceId f = at(b, s).first_face;
  if (!f.valid() || at(b, f).next.valid())
    return std::nullopt;
  const LoopId o = at(b, f).first_loop;
  if (!o.valid() || at(b, o).next.valid())
    return std::nullopt;
  if (at(b, o).first.valid())
    return std::nullopt;
  const VertexId v = at(b, o).vertex;
  if (!v.valid())
    return std::nullopt;

  // l leaves the body's lump list by the same `next` chain that built it.
  if (b.first_lump == l) {
    b.first_lump = at(b, l).next;
  } else {
    for (LumpId x = b.first_lump; x.valid(); x = at(b, x).next) {
      if (at(b, x).next != l)
        continue;
      at(b, x).next = at(b, l).next;
      break;
    }
  }

  at(b, l).alive = false;
  at(b, s).alive = false;
  at(b, f).alive = false;
  at(b, o).alive = false;
  at(b, v).alive = false;
  return KvfsResult{s, f, o, v};
}

}  // namespace cad::topo
