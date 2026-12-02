// through_check.hpp — check_through_recess: may a through hole go from this access face through to
// this exit face.
//
// What this checks. A hole cut with `depth through` (D-065 point 2) starts on a planar access face,
// goes straight in along that face's plane normal N and stops at a plane exit face parallel to the
// access face and facing back along N. Depth is the distance between the two planes. Three things
// must hold, and the first failure in the order below ends the call so a bad input always reports the
// same error:
//   1. The exit is a live, unreversed plane face, not the access face itself.
//   2. The access face and the column between the faces pass check_recess with through true: the
//      access face's own conditions 1 and 2, and condition 3 with a box that stops tol above the
//      plane at depth.
//   3. The exit face takes the ring: its edges are out of the way of the ring pushed down into the
//      exit's plane, and the ring's point lies in the exit's region.
//
// Why the exit is judged first. A wrong exit makes the answers about the access face meaningless: the
// depth, the column and the exit's own edges all depend on which face the hole is meant to come out
// of, so a call naming an impossible exit is refused before any of them is measured (D-065 point 3).
//
// Why the column test stops tol above the exit. The exit itself and whatever lies under it are not in
// the hole's way — the hole ends there — so check_recess's condition 3 box ends tol above the plane at
// depth rather than reaching tol below it (recess_check.hpp, through true).
//
// Why the exit's edges are checked at all. They are recess condition 2 seen from below: an edge of the
// exit face crossing the ring's padded box means the hole would break out through that edge or land on
// it, which is the same failure as a ring crossing an edge of the face it is cut into. A disc's rim
// (the floor of a round recess cut from the other side) has no vertex polygon to test, so it is judged
// by its circle: the ring is held when every corner of the padded box lies strictly inside it, exactly
// as check_recess treats a rim.
//
// What this does not check. That exit is the face a through hole actually lands on — find_exit_face
// (through_exit.hpp) chooses that one, nearest below the access face — and that the ring is wholly
// within the exit face: step 6 tests one point of the ring against the exit's region, as condition 2b
// tests one point against the access face. Every test is a box or a region test, never a curve, so a
// placement that might be wrong is refused instead of cut. The ring's closure, simplicity and
// orientation are not rechecked; the ring constructors of ring2.hpp own those.
//
// Cost: O(edges of the exit face + edges of the body); it calls check_recess at most once. Thread
// safety: reads b only, so concurrent calls on a shared body are safe.
//
// Decisions: D-065 (through depth), D-004 (reproducible results).
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "cad/geom/bounds.hpp"
#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/through_exit.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why a through hole may not be cut to this exit face. none when it may.
enum class ThroughCheckError : std::uint8_t {
  none,
  face,               // the access face or the room in between: face = check_recess's result
  bad_exit,           // the exit face is not one a through hole can come out of here
  exit_crosses_edge,  // index = an edge of the exit face in the way of the ring
  exit_outside_face,  // the ring's point is not in the exit face's region
};

// The result of check_through_recess: the reason a through hole may not be cut, and where.
struct ThroughCheck {
  ThroughCheckError error = ThroughCheckError::none;
  PlacementCheck face;      // check_recess's result when error == face
  std::uint32_t index = 0;  // the exit's edge for exit_crosses_edge
};

// May ring be cut as a through hole from face of body b down to the exit face exit, depth the distance
// between the two planes and tol the tolerance? Returns the first failure in the fixed order below and
// where it is, or none when the hole may be cut. Preconditions: b passes check_topology and the edges
// of face and exit lie in their planes. Steps, the first failure ending the call:
//   1. bad_exit unless exit is in range, alive, not reversed, not equal to face, and on a plane in
//      range.
//   2. face, with face = check_recess(b, face, ring, depth, tol, true), when face is not in range, not
//      alive, reversed, or not on a plane in range — check_recess names the reason.
//   3. P = face's plane, E = exit's plane, N = P.normal, d = dot(P.origin - E.origin, N): bad_exit
//      unless dot(E.normal, N) <= -1 + 1e-12 and |d - depth| <= tol.
//   4. pc = check_recess(b, face, ring, depth, tol, true); face, with face = pc, unless pc is none.
//   5. rb = g::ring_box(ring), and the four points g::point_at(P, u, v) - N * depth for u in
//      {rb.lo.x - tol, rb.hi.x + tol} and v in {rb.lo.y - tol, rb.hi.y + tol}, each projected into E.
//      eb = the 2D box of those four. For each loop of exit in list order and each coedge of it,
//      exit_crosses_edge with that edge's index. For the first loop when it is one coedge on a circle
//      edge in range (a disc's rim): unless every one of the four projected points lies strictly
//      inside that circle (its distance to g::project(E, the circle's centre) < its radius). Any other
//      edge: when detail::overlap2(detail::edge_box_uv(b, E, edge), eb).
//   6. exit_outside_face unless detail::in_face_region(b, exit, E, q, tol) for q = g::project(E,
//      g::point_at(P, ring.edges[0].start.x, ring.edges[0].start.y) - N * depth).
//   7. none.
// tol is a distance in b's units, finite and > 0 for the calls that get past step 4. Reads b only, so
// concurrent calls on a shared body are safe.
inline ThroughCheck check_through_recess(const cad::topo::Body& b, cad::topo::FaceId face,
                                         const cad::geom::Ring& ring, cad::topo::FaceId exit,
                                         double depth, double tol) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  ThroughCheck out;

  // 1. The exit face first: a wrong exit makes every measurement below meaningless.
  if (!t::in_range(b, exit) || !t::at(b, exit).alive || t::at(b, exit).reversed || exit == face) {
    out.error = ThroughCheckError::bad_exit;
    return out;
  }
  const t::SurfaceRef xs = t::at(b, exit).surface;
  if (xs.kind != t::SurfaceKind::plane || !t::in_range(b, xs)) {
    out.error = ThroughCheckError::bad_exit;
    return out;
  }

  // 2. The access face must be a live unreversed plane face too; check_recess names the reason.
  if (!t::in_range(b, face) || !t::at(b, face).alive || t::at(b, face).reversed) {
    out.error = ThroughCheckError::face;
    out.face = check_recess(b, face, ring, depth, tol, true);
    return out;
  }
  const t::SurfaceRef fs = t::at(b, face).surface;
  if (fs.kind != t::SurfaceKind::plane || !t::in_range(b, fs)) {
    out.error = ThroughCheckError::face;
    out.face = check_recess(b, face, ring, depth, tol, true);
    return out;
  }

  // 3. The exit must face straight back along the hole's axis at the depth given.
  const g::Plane P = b.planes[fs.index];
  const g::Plane E = b.planes[xs.index];
  const g::Vec3 N = P.normal;
  const double d = cad::math::dot(P.origin - E.origin, N);
  if (!(cad::math::dot(E.normal, N) <= -1.0 + 1e-12) || !(std::fabs(d - depth) <= tol)) {
    out.error = ThroughCheckError::bad_exit;
    return out;
  }

  // 4. The access face and the column down to tol above the exit.
  const PlacementCheck pc = check_recess(b, face, ring, depth, tol, true);
  if (pc.error != PlacementError::none) {
    out.error = ThroughCheckError::face;
    out.face = pc;
    return out;
  }

  // 5. The ring pushed down into the exit's plane, and its box.
  const g::Box2 rb = g::ring_box(ring);
  const double us[2] = {rb.lo.x - tol, rb.hi.x + tol};
  const double vs[2] = {rb.lo.y - tol, rb.hi.y + tol};
  std::array<std::array<double, 2>, 4> cp{};
  std::size_t n = 0;
  for (const double u : us) {
    for (const double v : vs) {
      cp[n] = g::project(E, g::point_at(P, u, v) - N * depth);
      ++n;
    }
  }
  g::Box2 eb{cad::math::Point2{cp[0][0], cp[0][1]}, cad::math::Point2{cp[0][0], cp[0][1]}};
  for (std::size_t i = 1; i < cp.size(); ++i) {
    eb.lo.x = cp[i][0] < eb.lo.x ? cp[i][0] : eb.lo.x;
    eb.lo.y = cp[i][1] < eb.lo.y ? cp[i][1] : eb.lo.y;
    eb.hi.x = cp[i][0] > eb.hi.x ? cp[i][0] : eb.hi.x;
    eb.hi.y = cp[i][1] > eb.hi.y ? cp[i][1] : eb.hi.y;
  }

  // 5 continued: no edge of the exit face in the ring's way. A rim is judged by its circle.
  bool first_loop = true;
  for (t::LoopId l = t::at(b, exit).first_loop; l.valid(); l = t::at(b, l).next) {
    const bool outer = first_loop;
    first_loop = false;
    const t::CoedgeId first = t::at(b, l).first;
    if (!first.valid()) {
      continue;
    }
    const t::EdgeId fe = t::at(b, first).edge;
    const t::Edge& fed = t::at(b, fe);
    if (outer && (t::at(b, first).next == first) && fed.curve.kind == t::CurveKind::circle &&
        t::in_range(b, fed.curve)) {
      const g::Circle& C = b.circles[fed.curve.index];
      const std::array<double, 2> cv = g::project(E, C.frame.origin);
      const cad::math::Point2 centre{cv[0], cv[1]};
      for (const std::array<double, 2>& c : cp) {
        const cad::math::Point2 p{c[0], c[1]};
        if (!(cad::math::distance(p, centre) < C.radius)) {
          out.error = ThroughCheckError::exit_crosses_edge;
          out.index = fe.index;
          return out;
        }
      }
      continue;
    }
    t::CoedgeId c = first;
    do {
      const t::EdgeId e = t::at(b, c).edge;
      if (detail::overlap2(detail::edge_box_uv(b, E, e), eb)) {
        out.error = ThroughCheckError::exit_crosses_edge;
        out.index = e.index;
        return out;
      }
      c = t::at(b, c).next;
    } while (c.valid() && !(c == first));
  }

  // 6. The ring's point lies in the exit's region. Step 4 showed the ring has at least one edge.
  const std::array<double, 2> quv =
      g::project(E, g::point_at(P, ring.edges[0].start.x, ring.edges[0].start.y) - N * depth);
  if (!detail::in_face_region(b, exit, E, cad::math::Point2{quv[0], quv[1]}, tol)) {
    out.error = ThroughCheckError::exit_outside_face;
    return out;
  }

  // 7. The hole may be cut.
  return out;
}

}  // namespace cad::ops
