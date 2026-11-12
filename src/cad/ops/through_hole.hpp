// through_hole.hpp — add_through_hole: the topology of a through hole cut from one face of a shell to
// another (T-096), built with the Euler operators of cad/topo/euler.hpp only.
//
// What a through hole is topologically. A prismatic hole between two faces of one shell: the hole's
// m-sided ring on the face it starts at (`top`), the same ring on the face it lands on (`bottom`),
// carried by `depth`, and m side faces lining the wall between the two rings. `top` gets one more hole
// loop, `bottom` gets one more hole loop, and the shell's genus rises by one — the kfmrh of step 7 is
// what raises it — so V - E + 2F - L of the shell drops by 2. It is the topology of a plate with
// holes: call it once per hole. A later task adds geometry and input checks (a `make_plate`), as
// make_prism does for prism_topology.
//
// Topology only: surfaces and curves are left none (SurfaceKind::none, CurveKind::none), which is
// what the operators leave them. The caller adds the geometry afterwards (see "Geometry" below).
//
// The sequence, in this order, with m = hole.size() and the live-entity counts relative to the state
// on entry:
//   step                                            V    E    F    L
//   1. the bridge: mev out to the first hole point  +1   +1    0    0
//   2. m-1 more mev: the rest of the top ring       +m   +m    0    0
//   3. one mef closes it: the cap face              +m   +m+1  +1   +1
//   4. kemr kills the bridge: top's hole loop       +m   +m    +1   +2
//   5. m mev down by depth: the bottom ring         +2m  +2m   +1   +2
//   6. m mef split off the sides                    +2m  +3m   +m+1 +m+2
//   7. kfmrh merges the cap into bottom             +2m  +3m   +m   +m+2
// which is ΔV +2m, ΔE +3m, ΔF +m, ΔL +m+2, ΔS 0 and ΔG +1.
//
// Why each step is there.
//   1. mev hangs a new vertex off an existing vertex of the loop, so the first hole point needs a
//      vertex of top's outer ring to start from: the bridge edge runs from that anchor to Q0. Step 4
//      kills it again.
//   2. The other m-1 hole points hang off the previous one, one mev each, so the ring is a chain of
//      spurs in top's outer loop l.
//   3. One mef from the end of the bridge to the last hole point closes the chain into a face: the
//      cap, the top end of the hole's prism.
//   4. kemr removes the bridge and gives top its hole loop. It is called on br.c2 (Q0 -> anchor), not
//      on br.c1, because kemr leaves in the loop it was called on the part of the ring that starts at
//      c.next: for br.c2 that part is the outer ring, so l keeps it and stays first in top's loop
//      list, and the hole ring goes to the new loop, which kemr puts right after l. Called on br.c1
//      it would move the outer ring to the new loop instead, and top would list a hole loop first.
//   5, 6. The cap is swept down exactly as prism_topology's stages 4 and 5 build a prism: d[k] is the
//      coedge of the cap's loop that ends at Qk, so one mev there hangs Hk under Qk (stage 4), and
//      one mef between consecutive w coedges cuts away the side face over Qk -> Q(k+1) (stage 5).
//   7. kfmrh kills the cap face and moves its ring of H points to bottom, where it is a hole loop.
//      That merge is what turns the hole's prism into a through hole and raises the genus by one; the
//      cap has exactly one loop there, which is what kfmrh requires.
// The bridge edge is dead afterwards. Its record and its two coedges keep their slots (D-009: nothing
// is reused), so the indices below count it.
//
// Which entity is which, and why that is fixed. Every entity the hole gets comes from one operator
// call and each operator appends its records, so the sequence decides the index of every vertex, edge,
// face and loop (D-009: creation order is entity order). Names in later milestones are derived from
// those indices, so a change to the order or the number of calls silently renames entities. With
// m = hole.size(): the hole's top vertices Q0 .. Q(m-1) are first_top + k and its bottom vertices
// H0 .. H(m-1) are first_top + m + k; the side over hole edge Qk -> Q(k+1) is face first_side + k.
//
// The rings that result, as start vertices read from each loop's `first`:
//   top_loop                     Q0, Q(m-1), ..., Q1
//   bottom_loop                  H(m-1), H0, H1, ..., H(m-2)
//   side first_side + k          H(k+1), Hk, Qk, Q(k+1)   (indices mod m)
// The loop order is fixed too: top's list becomes [outer, this hole, holes cut earlier, newest first]
// because kemr inserts the new loop right after the outer loop; bottom's becomes
// [outer, holes cut earlier, this hole] because kfmrh appends. The top anchor — the vertex the bridge
// starts from — is end(b, x) with x the `first` of top's outer loop when the call begins; kemr moves
// that loop's `first` to the coedge after x, so a second hole bridges from the next vertex of the
// outer ring.
//
// Geometry, for the caller that adds it (topology does not depend on it). The hole points must lie in
// top's plane, strictly inside its outer ring and outside its other holes, anticlockwise seen from the
// side top's outward normal points to — the same sense as top's outer ring — and `depth` must carry
// them onto bottom's plane. Then every new outer ring (the sides) runs anticlockwise about its face's
// outward normal and every hole ring (top's and bottom's) clockwise, as cad/topo/body.hpp's
// orientation conventions require.
//
// Failure. The preconditions are checked in the order the contract gives; if one fails,
// add_through_hole returns std::nullopt and changes nothing. Once they hold, every operator call it
// makes succeeds, so each result is used directly.
//
// Complexity: O(m) operator calls. Each is O(1) except mef, whose relink walks the coedges that move
// to the new loop; that walk is O(m) here, so O(m²) at most.
//
// Thread safety: writes b and nothing else; no global state. Not noexcept: the body's vectors may
// allocate. Every record is read through `at` after each operator call, never through a reference
// that an append of the same kind could have moved (the reallocation hazard, cad/topo/euler.hpp).
//
// Only <cstddef>, <optional>, <vector>, cad/math/point3.hpp, cad/math/vec3.hpp, cad/topo/body.hpp
// and cad/topo/euler.hpp.
#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace cad::ops {

// What add_through_hole made. With m = hole.size(): the hole's top vertices Q0 .. Q(m-1) are
// first_top + k and its bottom vertices H0 .. H(m-1) are first_top + m + k (vertex indices); the side
// over hole edge Qk -> Q(k+1) is face first_side + k (face indices).
struct ThroughHole {
  cad::topo::LoopId top_loop;     // the hole loop of `top`
  cad::topo::LoopId bottom_loop;  // the hole loop of `bottom`
  cad::topo::FaceId first_side;
  cad::topo::VertexId first_top;
};

// Cut a through hole from face `top` to face `bottom` of one shell: the hole's ring on top runs
// through hole[0] .. hole(m-1) and its ring on bottom through hole[k] + depth. Count change: ΔV +2m,
// ΔE +3m, ΔF +m, ΔL +m+2 (live entities), ΔS 0, ΔG +1, so V - E + 2F - L of the shell drops by 2.
// Surfaces and curves are left none; the caller adds the geometry (this file's header).
//
// Preconditions, checked in this order; if one fails, return std::nullopt and change nothing:
//   1. m = hole.size() >= 3;
//   2. in_range(b, top), at(b, top).alive, in_range(b, bottom), at(b, bottom).alive, top != bottom;
//   3. at(b, top).shell == at(b, bottom).shell;
//   4. l = at(b, top).first_loop is valid and at(b, l).first is valid (top's outer loop has coedges).
// The steps are the seven of this file's header. Every operator call below succeeds once the
// preconditions hold, so its result is used directly.
//
// Precondition: b has no topological defect (check_topology is empty). Not noexcept: the body's
// vectors may allocate.
inline std::optional<ThroughHole> add_through_hole(cad::topo::Body& b, cad::topo::FaceId top,
                                                   cad::topo::FaceId bottom,
                                                   const std::vector<cad::math::Point3>& hole,
                                                   cad::math::Vec3 depth) {
  const std::size_t m = hole.size();
  if (m < 3)
    return std::nullopt;
  if (!cad::topo::in_range(b, top) || !cad::topo::at(b, top).alive)
    return std::nullopt;
  if (!cad::topo::in_range(b, bottom) || !cad::topo::at(b, bottom).alive)
    return std::nullopt;
  if (top == bottom)
    return std::nullopt;
  if (cad::topo::at(b, top).shell != cad::topo::at(b, bottom).shell)
    return std::nullopt;
  const cad::topo::LoopId l = cad::topo::at(b, top).first_loop;
  if (!l.valid() || !cad::topo::at(b, l).first.valid())
    return std::nullopt;

  // 1. The bridge. x is top's outer ring's first coedge, read once: the anchor is end(b, x), and Q0
  // is the new vertex the bridge hangs off it.
  const cad::topo::CoedgeId x = cad::topo::at(b, l).first;
  const cad::topo::MevResult br = *cad::topo::mev(b, l, x, hole[0]);
  const cad::topo::VertexId first_top = br.vertex;

  // 2. The ring: mev k hangs Qk off the end of the previous mev's coedge, so d[k] is the coedge of l
  // that ends at Qk.
  std::vector<cad::topo::CoedgeId> d(m);
  cad::topo::CoedgeId prev = br.c1;
  for (std::size_t k = 1; k < m; ++k) {
    prev = cad::topo::mev(b, l, prev, hole[k])->c1;
    d[k] = prev;
  }

  // 3. Close it: the new edge runs Q0 -> Q(m-1). l keeps the outer ring, the bridge and the hole ring
  // backwards; cap.face takes the ring Q0, Q1, ..., Q(m-1) in loop cap.loop.
  const cad::topo::MefResult cap = *cad::topo::mef(b, l, br.c1, prev);
  d[0] = cap.n2;

  // 4. Kill the bridge, from the hole side, so the outer ring stays in l (see the header).
  const cad::topo::LoopId top_loop = cad::topo::kemr(b, br.c2)->loop;

  // 5. Down: Hk hangs under Qk on the coedge of cap.loop that ends there.
  std::vector<cad::topo::CoedgeId> w(m);
  for (std::size_t k = 0; k < m; ++k)
    w[k] = cad::topo::mev(b, cap.loop, d[k], hole[k] + depth)->c1;

  // 6. The sides: the new edge of mef k runs Hk -> H(k+1), so face first_side + k is the side over
  // Qk -> Q(k+1), and cap.loop is left with the ring of the H points.
  cad::topo::CoedgeId a = w[0];
  cad::topo::FaceId first_side{};
  for (std::size_t k = 0; k < m; ++k) {
    const cad::topo::MefResult r = *cad::topo::mef(b, cap.loop, a, w[(k + 1) % m]);
    if (k == 0)
      first_side = r.face;
    a = r.n1;
  }

  // 7. The cap dies and its loop becomes bottom's last loop.
  cad::topo::kfmrh(b, bottom, cap.face);

  return ThroughHole{top_loop, cap.loop, first_side, first_top};
}

}  // namespace cad::ops
