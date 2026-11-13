// recess_topology.hpp — add_recess_topology: the topology of a recess (T-130), built with the Euler
// operators of cad/topo/euler.hpp only.
//
// What a recess is topologically. A ring of m points lying inside one planar face of the body, pushed
// into the body by `depth`: the face gains one more hole loop (the ring Q, at the top), the recess gets
// m wall faces — one under each ring edge — and a floor bounded by the ring H at the bottom. It is the
// topology of the bracket's `cable_slot` (m = 8, the rounded rectangle of T-129's rounded_rect_ring)
// and of each `mount[k]` hole (m = 1: one closed circle edge, a seam edge down the wall and one closed
// circle at the bottom). See docs/algorithms/recess.md. Unlike a through hole, m may be 1 or 2.
//
// Topology only: surfaces and curves are left none, which is what the operators leave them. The caller
// adds the geometry afterwards.
//
// The sequence is steps 1 to 6 of add_through_hole (src/cad/ops/through_hole.hpp, where each step is
// documented) with no step 7: what kfmrh merges into the bottom face there — the cap — stays here, and
// it is the floor. Nothing else changes, so the count table is that of through_hole.hpp through step 6
// (live entities, relative to the state on entry, m = ring.size()):
//   step                                            V    E    F    L
//   1. the bridge: mev out to the first ring point  +1   +1    0    0
//   2. m-1 more mev: the rest of the top ring       +m   +m    0    0
//   3. one mef closes it: the cap face              +m   +m+1  +1   +1
//   4. kemr kills the bridge: the face's hole loop  +m   +m    +1   +2
//   5. m mev down by depth: the bottom ring         +2m  +2m   +1   +2
//   6. m mef split off the walls                    +2m  +3m   +m+1 +m+2
// which is ΔV +2m, ΔE +3m, ΔF +m+1, ΔL +m+2. The bridge edge is dead afterwards. Its record and its
// two coedges keep their slots (D-009: nothing is reused).
//
// m = 1. Steps 3 and 6 call mef with a == z, which makes a closed edge (cad/topo/euler.hpp: "a == z
// (E is closed at that vertex)"), so the ring's single point carries a circle and the wall a seam: the
// wall loop reads the top circle, the bottom circle and the seam edge down the wall, twice round. That
// is also why the wall and the floor swap. With a == z the new loop of step 6 is n2 alone — the bottom
// circle, so that face is the floor — while the old cap loop keeps the top circle, the seam twice and
// the bottom circle, which is the wall. With m >= 2 the cap is the floor and each mef of step 6 makes
// one wall.
//
// The rings that result, as start vertices read from each loop's `first`, and the edge directions
// (k + 1 taken mod m):
//   top_loop          Q0, Q(m-1), ..., Q1
//   floor's loop      H(m-1), H0, ..., H(m-2)
//   walls[k]'s loop   H(k+1), Hk, Qk, Q(k+1)
// top_edges[k] runs Q_k -> Q(k+1) (the edge's v0 then v1), except top_edges[m-1] — the cap's closing
// edge — which runs Q0 -> Q(m-1), against the ring, so the geometry task must read that edge's v0
// rather than assume it is Q_k. bottom_edges[k] runs H_k -> H(k+1) and verticals[k] runs Q_k -> H_k.
//
// What the caller must guarantee geometrically (the conditions of docs/algorithms/recess.md; none of
// this is checked here): the ring lies in the face's plane, strictly inside its outer ring and outside
// its other holes, anticlockwise seen from the side the face's outward normal points to, and `depth`
// carries the ring into the body.
//
// Which entity is which, and why that is fixed. Every entity the recess gets comes from one operator
// call and each operator appends its records, so the sequence decides the index of every vertex, edge,
// face and loop (D-009: creation order is entity order). Names in later milestones are derived from
// those indices, so a change to the order or the number of calls silently renames entities.
//
// Complexity: O(m) operator calls. Each is O(1) except mef, whose relink walks the coedges that move
// to the new loop; that walk is O(m²) at most.
//
// Thread safety: writes b and nothing else; no global state. Not noexcept: the body's vectors may
// allocate. Every record is read through `at` after each operator call, never through a reference that
// an append of the same kind could have moved (the reallocation hazard, cad/topo/euler.hpp).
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

// The entities a recess made, by ring position k = 0 .. m-1 (Q_k = ring[k], H_k = ring[k] + depth,
// k + 1 taken mod m).
struct RecessTopology {
  cad::topo::LoopId top_loop;                  // the face's new hole loop (ring Q)
  cad::topo::FaceId floor;                     // the face bounded by the H ring
  std::vector<cad::topo::FaceId> walls;        // walls[k]: the wall under ring edge Q_k -> Q_{k+1}
  std::vector<cad::topo::VertexId> top;        // top[k] = Q_k
  std::vector<cad::topo::VertexId> bottom;     // bottom[k] = H_k
  std::vector<cad::topo::EdgeId> top_edges;    // top_edges[k] joins Q_k and Q_{k+1}
  std::vector<cad::topo::EdgeId> bottom_edges; // bottom_edges[k] joins H_k and H_{k+1}
  std::vector<cad::topo::EdgeId> verticals;    // verticals[k] joins Q_k and H_k
};

// Cut a recess into face `face`: the ring runs through ring[0] .. ring(m-1) at the face's surface and
// its ring at the bottom through ring[k] + depth, with m = ring.size(). m may be 1; every vector of the
// result has m entries. Surfaces and curves are left none; the caller adds the geometry (this file's
// header). Count change: ΔV +2m, ΔE +3m, ΔF +m+1, ΔL +m+2 (live entities).
//
// The checks, in this order; if one fails, return std::nullopt and change nothing:
//   1. m >= 1;
//   2. in_range(b, face) and at(b, face).alive;
//   3. with l = at(b, face).first_loop: in_range(b, l), at(b, l).alive and at(b, l).first.valid().
// The steps are the six of this file's header — steps 1 to 6 of add_through_hole with no step 7. Once
// the checks hold, every operator call below succeeds, so its result is used directly.
//
// Precondition: b has no topological defect (check_topology is empty). Not noexcept: the body's
// vectors may allocate.
inline std::optional<RecessTopology> add_recess_topology(cad::topo::Body& b, cad::topo::FaceId face,
                                                         const std::vector<cad::math::Point3>& ring,
                                                         cad::math::Vec3 depth) {
  const std::size_t m = ring.size();
  if (m < 1)
    return std::nullopt;
  if (!cad::topo::in_range(b, face) || !cad::topo::at(b, face).alive)
    return std::nullopt;
  const cad::topo::LoopId l = cad::topo::at(b, face).first_loop;
  if (!cad::topo::in_range(b, l) || !cad::topo::at(b, l).alive || !cad::topo::at(b, l).first.valid())
    return std::nullopt;

  // 1. The bridge out to Q0.
  const cad::topo::MevResult br = *cad::topo::mev(b, l, cad::topo::at(b, l).first, ring[0]);

  // 2. The rest of the top ring, as spurs in l.
  std::vector<cad::topo::CoedgeId> d(m);
  std::vector<cad::topo::VertexId> top(m);
  std::vector<cad::topo::EdgeId> top_edges(m);
  top[0] = br.vertex;
  cad::topo::CoedgeId prev = br.c1;
  for (std::size_t k = 1; k < m; ++k) {
    const cad::topo::MevResult r = *cad::topo::mev(b, l, prev, ring[k]);
    prev = r.c1;
    d[k] = r.c1;
    top[k] = r.vertex;
    top_edges[k - 1] = r.edge;
  }

  // 3. Close the ring: the cap. For m = 1, prev is br.c1, so a == z and the edge is closed.
  const cad::topo::MefResult cap = *cad::topo::mef(b, l, br.c1, prev);
  d[0] = cap.n2;
  top_edges[m - 1] = cap.edge;

  // 4. Kill the bridge; the face keeps its outer loop and gains the hole loop.
  const cad::topo::LoopId top_loop = cad::topo::kemr(b, br.c2)->loop;

  // 5. Down: Hk hangs under Qk.
  std::vector<cad::topo::CoedgeId> w(m);
  std::vector<cad::topo::VertexId> bottom(m);
  std::vector<cad::topo::EdgeId> verticals(m);
  for (std::size_t k = 0; k < m; ++k) {
    const cad::topo::MevResult r = *cad::topo::mev(b, cap.loop, d[k], ring[k] + depth);
    w[k] = r.c1;
    bottom[k] = r.vertex;
    verticals[k] = r.edge;
  }

  // 6. The walls, one mef per ring edge.
  std::vector<cad::topo::FaceId> walls(m);
  std::vector<cad::topo::EdgeId> bottom_edges(m);
  cad::topo::CoedgeId a = w[0];
  for (std::size_t k = 0; k < m; ++k) {
    const cad::topo::MefResult r = *cad::topo::mef(b, cap.loop, a, w[(k + 1) % m]);
    bottom_edges[k] = r.edge;
    walls[k] = r.face;
    a = r.n1;
  }

  // 7. The cap stays as the floor. With m = 1 the mef of step 6 closed the bottom circle, so the wall
  // is the face of that mef and the cap is the floor.
  cad::topo::FaceId floor = cap.face;
  if (m == 1) {
    floor = walls[0];
    walls[0] = cap.face;
  }

  return RecessTopology{top_loop, floor,  std::move(walls),   std::move(top),
                        std::move(bottom), std::move(top_edges), std::move(bottom_edges),
                        std::move(verticals)};
}

}  // namespace cad::ops
