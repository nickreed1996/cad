// recess_check.hpp — check_recess: may a recess be cut into this planar face at this ring?
//
// What this checks
// docs/algorithms/recess.md gives the conditions that make the direct Euler construction of
// add_recess (T-131) correct. check_recess tests condition 1 (no edge of the profile ring is tiny),
// condition 2 (the ring lies strictly inside the face) and condition 3 (no other face of the body is
// near the volume the recess removes). add_recess assumes the result of this check: cutting where it
// returns none is what its Euler sequence can build; anything else is refused here rather than cut
// wrongly. The ring's closure, simplicity and orientation are not rechecked; recess.md leaves those
// to the ring constructors of ring2.hpp.
//
// Why each test is conservative
// Every geometric test compares bounding boxes, never curves, so a placement that might be wrong is
// refused instead of cut. Condition 2a compares the ring's box padded by tol against each edge of the
// face: a circle edge contributes the box of the arc it covers, not of its whole circle (see
// detail::edge_box_uv). The whole circle was too wide: the circle of a rounded outer corner reaches a
// diameter into the face, refusing a ring well clear of the corner. An arc's box is still a box, so a
// ring in the corner of that box is refused even when the arc itself misses it, and a closed circle
// edge (t1 - t0 = 2 pi) still gets its whole circle. Condition 2b
// tests one point of the ring (its first start point) against each loop. Condition 3 compares the
// recess box against the 3D box of every other live face, built from the arc box of each circle
// edge and the two vertices of each other edge, so a face is refused even when only the part of it
// outside the box would be safe.
//
// The arc boxes come from cad::geom::arc_extent and cad::geom::arc_box, which use std::atan2,
// std::cos and std::sin, so they agree between builds only within a tolerance (D-004) and only
// enlarge what they bound: arc_extent pads the arc's ends. Every test above is a refusal test, so a
// box that is a little too large only refuses more.
//
// Tolerance padding
// tol pads the ring's box on all four sides in the face's plane (used for conditions 2a and the
// floor-to-face direction of condition 3). The 3D box of condition 3 spans the plane's normal from
// tol above the face to tol below the floor at depth, so a face level with the face or just under the
// floor is caught too.
//
// Why step 5 may use straight chords for arcs
// The inside test of condition 2b uses the polygon of each loop's vertices. After step 4 the test
// point lies outside every edge box of the face, and the region between an arc and its chord lies
// inside that arc's box, so the point is inside the true loop exactly when it is inside the polygon
// of its vertices. The argument is unchanged now that an edge's box is the arc's own box rather than
// its whole circle's: the region between an arc and its chord lies inside the box of the arc (the box
// of a set holds its convex hull), so a point outside the arc's box is outside it too.
//
// A disc
// A disc is a planar face whose first loop is one coedge on one closed circle edge: the flat end of a
// round boss (make_cylinder_solid). Its three box tests refuse every recess. Step 4 boxes the rim by
// its circle, and the box of a full circle covers the whole face, so it meets any ring's padded box.
// Step 5 asks whether a point is inside the polygon of the outer loop's vertices, and a rim has one
// vertex. Step 6 compares the recess box with the box of every other face, and the box of the boss's
// own wall is the whole boss. For a disc: step 4 judges the rim by its circle instead — the recess
// meets the rim unless every corner of the padded box lies strictly inside the circle; step 5 passes
// the first loop without the polygon test; step 6 skips the face across the rim when that face is a
// cylinder, reversed or not, or an unreversed cone that widens away from the disc
// (detail::rim_wall), and skips every other face that clears_axis reports as clear of the recess's
// axis. Every other edge, loop and face is judged as before.
// Why the disc tests stay conservative: it is the corners of the padded BOX that must be inside the
// circle, so a round hole near the rim can be refused though the hole itself would fit. Why skipping
// the wall is safe: a disc's plane normal points out of the body, so the body is below the disc. An
// unreversed cylinder across the rim has its material inside it: it is the outside of a boss and goes
// down from the rim, around the recess. A reversed cylinder has its material outside it: it is the
// wall of a hole and rises from the rim, away from the body under the floor — it cannot go down from
// the rim, because then the space under the disc would be material on both sides of it. Either way a
// recess whose padded box lies strictly inside the rim circle never meets the wall: the boss wall
// surrounds it at any depth, and the hole wall is above the floor while the recess goes below it. The
// wall's box does meet the recess's — they share the floor's level, padded by tol — which is why the
// wall is skipped rather than tested. A cone wall (D-022) is skipped the
// same way only at the cone's narrow end: there the body gets wider going in, so as with a cylinder a
// recess inside the rim circle stays inside the wall at any depth. At the wide end the body gets
// narrower going in and a recess near the rim would come out through the wall, so rim_wall does not
// skip the wall there.
// Why skipping a face that clears the axis is safe: the recess goes straight down along P.normal and
// lies inside the cylinder of radius reach about the line through the rim's centre along P.normal.
// reach is the distance of the farthest corner of the padded BOX from the rim's centre, so a round
// hole is treated as its bounding square. A face clears_axis accepts has no point within reach of
// that axis, at any depth, so the recess cannot touch it and its box says nothing useful. The distance
// is from the rim's centre, not the plane's origin: a turned solid's axis need not pass through its
// base plane's origin.
// What still stops a recess on a disc: a disc is never clear of the axis, so the disc at the far end
// of the boss still stops a recess that would go through it; a wall or shoulder that comes within
// reach of the axis; a reversed cone across the rim, which rim_wall does not report; a recess whose
// padded box reaches the rim circle; every face that is not coaxial with the recess. The floor of a
// round hole takes a recess: the face across its rim is a reversed cylinder, which rim_wall reports
// and step 6 skips — a stepped hole, the shape of a counterbore.
// The axis test lifts the wide-end limit above: at the wide end of a cone-walled boss the wall is
// clear once the padded box stays inside the cone's narrow radius, and such a recess is accepted; a
// recess whose padded box reaches that radius still stops at the wall.
//
// Why the first failure, in a fixed order, with an index
// The steps run in the order given below and the first failure ends the call, so a bad input always
// reports the same error. The index names where the failure is (the ring edge, the face's edge, the
// loop or the other face) so a part file's error message can name it. Fixed order and fixed indices
// keep that message bit-identical between runs (D-004).
//
// What a caller does with each error
// bad_face, not_planar, reversed_face, bad_tolerance, bad_depth and bad_ring say the call itself is
// wrong: pick a live, non-reversed planar face and pass a positive finite depth and tolerance and a
// ring built by one of the ring2 constructors. small_edge, crosses_edge, outside_face and too_close
// say the placement is wrong: move the feature, or shrink it (a smaller ring, a shallower depth) so
// its padded boxes clear the named edge, loop or face. A feature that must cross a face edge or sit
// near another face is not a recess: it waits for the general booleans of booleans.md phase 2.
//
// Cost: O(edges of the face + edges of the body). Thread safety: reads b only, so concurrent calls
// on a shared body are safe.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/geom/arc_extent.hpp"
#include "cad/geom/bounds.hpp"
#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/axis_clear.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why a recess may not be cut. none when it may. index says where (see each).
enum class PlacementError : std::uint8_t {
  none,
  bad_face,       // face not in range or not alive
  not_planar,     // its surface is not a plane in range
  reversed_face,  // the face is reversed
  bad_tolerance,  // tol not finite and > 0
  bad_depth,      // depth not finite and > 0
  bad_ring,       // no edges, or one edge that is not an arc
  small_edge,     // index = k: line k not longer than tol, or arc k's radius not larger than tol
  crosses_edge,   // index = an edge of the face whose box meets the ring's padded box
  outside_face,   // index = a loop of the face: the ring is outside its outer loop or inside a hole
  too_close,      // index = another live face whose box meets the recess box
};

// The result of check_recess: the reason a recess may not be cut, and where.
struct PlacementCheck {
  PlacementError error = PlacementError::none;
  std::uint32_t index = 0;  // 0 unless the error above says otherwise
};

namespace detail {

// The box of edge e in plane p's (u, v). (u, v) of a point q is (dot(q - p.origin, p.x_dir),
// dot(q - p.origin, p.y_dir)), written g::project(p, q) below. A circle edge (curve.kind == circle,
// and the curve in range) covers the circle from angle ed.t0 to ed.t1 and gives the box of that arc:
// u and v are g::arc_extent(c, ed.t0, ed.t1, dir) for p.x_dir and p.y_dir, each shifted by the
// negative dot of p.origin with the same dir (ou and ov, the fixed expressions below, D-004). A
// closed circle edge (t1 - t0 = 2 pi) gets its whole circle. Conservative: an arc's box bounds the
// arc, so a ring whose box meets it is refused even when the arc itself misses the ring. arc_extent
// pads the arc's ends and uses std::atan2, std::cos and std::sin, so this box is a bound only and
// agrees between builds within a tolerance. Any other edge gives the box of the (u, v) of its two
// vertices: lo the smaller and hi the larger of each coordinate, the box of the straight segment
// between them.
inline cad::geom::Box2 edge_box_uv(const cad::topo::Body& b, const cad::geom::Plane& p,
                                   cad::topo::EdgeId e) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  const t::Edge& ed = t::at(b, e);
  if (ed.curve.kind == t::CurveKind::circle && t::in_range(b, ed.curve)) {
    const g::Circle& c = b.circles[ed.curve.index];
    const cad::geom::Extent u = g::arc_extent(c, ed.t0, ed.t1, p.x_dir);
    const cad::geom::Extent v = g::arc_extent(c, ed.t0, ed.t1, p.y_dir);
    const double ou = p.origin.x * p.x_dir.x + p.origin.y * p.x_dir.y + p.origin.z * p.x_dir.z;
    const double ov = p.origin.x * p.y_dir.x + p.origin.y * p.y_dir.y + p.origin.z * p.y_dir.z;
    return {cad::math::Point2{u.lo - ou, v.lo - ov},
            cad::math::Point2{u.hi - ou, v.hi - ov}};
  }
  const std::array<double, 2> a = g::project(p, t::at(b, ed.v0).point);
  const std::array<double, 2> z = g::project(p, t::at(b, ed.v1).point);
  return {cad::math::Point2{a[0] < z[0] ? a[0] : z[0], a[1] < z[1] ? a[1] : z[1]},
          cad::math::Point2{a[0] > z[0] ? a[0] : z[0], a[1] > z[1] ? a[1] : z[1]}};
}

// The loop's polygon in plane p's (u, v): the (u, v) of t::start(b, c)'s point for each coedge c,
// from the loop's first along next until back at first. Empty if the loop has no coedge. Straight
// chords where the loop has arcs: valid for the inside test of condition 2b because a point that
// fails step 4's box test cannot lie between an arc and its chord.
inline std::vector<cad::math::Point2> loop_polygon(const cad::topo::Body& b,
                                                  const cad::geom::Plane& p, cad::topo::LoopId l) {
  namespace t = cad::topo;
  std::vector<cad::math::Point2> poly;
  const t::CoedgeId first = t::at(b, l).first;
  if (!first.valid()) {
    return poly;
  }
  t::CoedgeId c = first;
  do {
    const std::array<double, 2> uv = cad::geom::project(p, t::at(b, t::start(b, c)).point);
    poly.push_back(cad::math::Point2{uv[0], uv[1]});
    c = t::at(b, c).next;
  } while (c.valid() && !(c == first));
  return poly;
}

// The 3D box of face f, for condition 3: start from an empty box; for each loop of f (first_loop
// along next) and each coedge of it (from first along next), a circle edge merges g::arc_box of its
// circle over the arc the edge covers (ed.t0 to ed.t1; a closed circle edge is the whole circle), any
// other edge expands the box by the points of its v0 and v1. Conservative: an arc's box bounds the
// arc, and a non-circle edge is bounded only by its two vertices, so a face is refused even when the
// part of it inside the recess box would be left alone. arc_box uses std::atan2, std::cos and
// std::sin, so this box is a bound only and agrees between builds within a tolerance. A face with no
// coedge keeps the empty box.
inline cad::math::Box3 face_box(const cad::topo::Body& b, cad::topo::FaceId f) {
  namespace t = cad::topo;
  cad::math::Box3 out = cad::math::empty_box();
  for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId first = t::at(b, l).first;
    if (!first.valid()) {
      continue;
    }
    t::CoedgeId c = first;
    do {
      const t::Edge& ed = t::at(b, t::at(b, c).edge);
      if (ed.curve.kind == t::CurveKind::circle && t::in_range(b, ed.curve)) {
        out = cad::math::merged(out, cad::geom::arc_box(b.circles[ed.curve.index], ed.t0, ed.t1));
      } else {
        out = cad::math::expanded(out, t::at(b, ed.v0).point);
        out = cad::math::expanded(out, t::at(b, ed.v1).point);
      }
      c = t::at(b, c).next;
    } while (c.valid() && !(c == first));
  }
  return out;
}

// Closed 2D boxes meet.
inline bool overlap2(const cad::geom::Box2& a, const cad::geom::Box2& c) {
  return a.lo.x <= c.hi.x && c.lo.x <= a.hi.x && a.lo.y <= c.hi.y && c.lo.y <= a.hi.y;
}

// The rim of face f: the edge of f's first loop when that loop is ONE coedge (its next is itself)
// on a closed circle edge (v0 == v1) whose curve is a circle in range — the round boundary of a
// disc, the flat end of a round boss. Gives that edge, invalid when f is no disc: no first loop, a
// loop with more than one coedge or no coedge, an edge that is not closed, a curve that is not a
// circle or out of range.
inline cad::topo::EdgeId rim_edge(const cad::topo::Body& b, cad::topo::FaceId f) {
  namespace t = cad::topo;
  const t::LoopId lr = t::at(b, f).first_loop;
  if (!lr.valid()) {
    return t::EdgeId{};
  }
  const t::CoedgeId cr = t::at(b, lr).first;
  if (!cr.valid() || !(t::at(b, cr).next == cr)) {
    return t::EdgeId{};
  }
  const t::EdgeId rim = t::at(b, cr).edge;
  const t::Edge& rim_ed = t::at(b, rim);
  if (!(rim_ed.v0 == rim_ed.v1) || rim_ed.curve.kind != t::CurveKind::circle ||
      !t::in_range(b, rim_ed.curve)) {
    return t::EdgeId{};
  }
  return rim;
}

// The wall across the rim from the disc f: the face that step 6 may skip, a cylinder (reversed or
// not) or an unreversed cone that widens away from the disc. In order: no wall when the rim is
// invalid, its coedge has no partner, or the face across it is invalid or is f itself; the face when
// its surface is a cylinder, reversed or not; no wall when the face is reversed, its surface is not a
// cone or is out of range in b.cones, or f is reversed or its surface is not a plane or is out of
// range in b.planes; the face when the dot product below is < 0; no wall otherwise.
// Why a cylinder whether or not it is reversed: a disc's plane normal points out of the body, so the
// body is below the disc. An unreversed cylinder has its material inside it: it is the outside of a
// boss and goes down from the rim, around the recess. A reversed cylinder has its material outside
// it: it is the wall of a hole and rises from the rim, away from the body under the floor — it cannot
// go down from the rim, because then the space under the disc would be material on both sides of it.
// Either way a recess whose padded box lies strictly inside the rim circle never meets the wall: the
// boss wall surrounds it at any depth, and the hole wall is above the floor while the recess goes
// below it. The wall's box does meet the recess's — they share the floor's level, padded by tol —
// which is why the wall is skipped rather than tested.
// Why a cone only at its narrow end: the dot product is between the cone's frame.normal, which
// points from the narrow end of the frustum to the wide end (D-022), and the disc's plane normal,
// which points out of the body. They are opposite exactly when the wide end is inside the body seen
// from the disc — the disc is the narrow end — and there the body gets wider going in, so a recess
// inside the rim circle stays inside the wall at any depth. At the wide end the body gets narrower
// going in and a recess near the rim would come out through the wall, so no wall is reported and it
// keeps refusing.
inline cad::topo::FaceId rim_wall(const cad::topo::Body& b, cad::topo::FaceId f,
                                  cad::topo::EdgeId rim) {
  namespace t = cad::topo;
  if (!rim.valid()) {
    return t::FaceId{};
  }
  const t::CoedgeId cr = t::at(b, t::at(b, f).first_loop).first;
  const t::CoedgeId pr = t::at(b, cr).partner;
  if (!pr.valid()) {
    return t::FaceId{};
  }
  const t::FaceId w = t::at(b, t::at(b, pr).loop).face;
  if (!w.valid() || w == f) {
    return t::FaceId{};
  }
  const t::SurfaceRef ws = t::at(b, w).surface;
  if (ws.kind == t::SurfaceKind::cylinder) {
    return w;
  }
  if (t::at(b, w).reversed) {
    return t::FaceId{};
  }
  const t::SurfaceRef fs = t::at(b, f).surface;
  if (ws.kind != t::SurfaceKind::cone || !(ws.index < b.cones.size()) || t::at(b, f).reversed ||
      fs.kind != t::SurfaceKind::plane || !(fs.index < b.planes.size())) {
    return t::FaceId{};
  }
  const double axis_dot = cad::math::dot(b.cones[ws.index].frame.normal,
                                         b.planes[fs.index].normal);
  if (!(axis_dot < 0.0)) {
    return t::FaceId{};
  }
  return w;
}

}  // namespace detail

// May ring be cut depth deep into face of body b, with tolerance tol? Returns the first failure in
// the fixed order below and where it is, or none when every condition of recess.md holds.
// through says the cut is a through hole whose exit face is checked elsewhere (check_through_recess):
// condition 3's box then stops tol above the plane at depth instead of reaching tol below it, because
// the exit face and whatever lies under it are not in that hole's way. Conditions 1 and 2 are
// unchanged. The five-argument form passes false.
// Preconditions: b passes check_topology (its loops are rings) and the edges of face lie in its
// plane. Steps, the first failure ending the call with the index given:
//   1. bad_face (face not in range or not alive), not_planar (its surface is not a plane in range),
//      reversed_face, bad_tolerance (tol not finite and > 0), bad_depth (depth not finite and > 0),
//      bad_ring (no edges, or one edge whose arc is false).
//   2. Condition 1. For k = 0 .. m-1 (m = ring.edges.size()): s = the edge's radius for an arc, else
//      the length from edges[k].start to edges[(k + 1) % m].start; small_edge with index k unless
//      s > tol.
//   3. P = the face's plane; rb = g::ring_box(ring); rp = rb padded by tol on all four sides.
//   4. Condition 2a. rim = detail::rim_edge(b, face); wall = detail::rim_wall(b, face, rim). For each
//      loop of the face in list order (first_loop along next) and each coedge of it: crosses_edge with
//      the coedge's edge index. For the coedge whose edge is rim (a disc's rim), the failure is that a
//      corner of rp is not strictly inside the rim's circle: with rc the circle of that edge and d the
//      point_at(P, u, v) of that corner (u in {rp.lo.x, rp.hi.x}, v in {rp.lo.y, rp.hi.y}) minus
//      rc.frame.origin, unless cad::math::length(d) < rc.radius for all four corners. Any other edge:
//      detail::edge_box_uv meets rp.
//   5. Condition 2b. p = edges[0].start. For each loop in list order, point_in_polygon against
//      detail::loop_polygon: the first loop must give inside, every other loop outside; otherwise
//      outside_face with that loop's index. A valid rim passes the first loop without the test.
//   6. Condition 3. box = the empty Box3 expanded by point_at(P, u, v) + P.normal * tol and
//      + P.normal * (through ? -(depth - tol) : -(depth + tol)) for u in {rp.lo.x, rp.hi.x} and
//      v in {rp.lo.y, rp.hi.y}. When
//      rim is valid: axis_c = the origin of the frame of the rim's circle and reach = the largest of
//      cad::math::length(point_at(P, u, v) - axis_c) over the same four corners; when rim is not
//      valid, reach is 0.0 and no face is skipped by the axis test. For each face index g = 0, 1, ...
//      in order, skipping the face itself, dead faces, (when it is valid) wall, and (when rim is
//      valid) every g for which clears_axis(b, g, axis_c, P.normal, reach, tol): too_close with index
//      g if cad::math::overlaps(detail::face_box(b, g), box).
//   7. none.
// Reads b only, so concurrent calls on a shared body are safe.
inline PlacementCheck check_recess(const cad::topo::Body& b, cad::topo::FaceId face,
                                   const cad::geom::Ring& ring, double depth, double tol,
                                   bool through) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  PlacementCheck out;

  // 1. The same checks add_recess makes, then tol, depth and the ring.
  if (!t::in_range(b, face) || !t::at(b, face).alive) {
    out.error = PlacementError::bad_face;
    return out;
  }
  const t::SurfaceRef surf = t::at(b, face).surface;
  if (surf.kind != t::SurfaceKind::plane || !t::in_range(b, surf)) {
    out.error = PlacementError::not_planar;
    return out;
  }
  if (t::at(b, face).reversed) {
    out.error = PlacementError::reversed_face;
    return out;
  }
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    out.error = PlacementError::bad_tolerance;
    return out;
  }
  if (!std::isfinite(depth) || !(depth > 0.0)) {
    out.error = PlacementError::bad_depth;
    return out;
  }
  const std::size_t m = ring.edges.size();
  if (m == 0 || (m == 1 && !ring.edges[0].arc)) {
    out.error = PlacementError::bad_ring;
    return out;
  }

  // 2. Condition 1: no edge of the ring is tiny.
  for (std::size_t k = 0; k < m; ++k) {
    const double s = ring.edges[k].arc
                         ? ring.edges[k].radius
                         : cad::math::length(ring.edges[(k + 1) % m].start - ring.edges[k].start);
    if (!(s > tol)) {
      out.error = PlacementError::small_edge;
      out.index = static_cast<std::uint32_t>(k);
      return out;
    }
  }

  // 3. The ring's box, padded by tol.
  const g::Plane P = b.planes[surf.index];
  const g::Box2 rb = g::ring_box(ring);
  const g::Box2 rp{cad::math::Point2{rb.lo.x - tol, rb.lo.y - tol},
                   cad::math::Point2{rb.hi.x + tol, rb.hi.y + tol}};

  // 4. Condition 2a: the padded ring box meets no edge of the face. The rim of a disc is judged by
  // its circle: every corner of rp must lie strictly inside it.
  const t::EdgeId rim = detail::rim_edge(b, face);
  const t::FaceId wall = detail::rim_wall(b, face, rim);
  for (t::LoopId l = t::at(b, face).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId first = t::at(b, l).first;
    if (!first.valid()) {
      continue;
    }
    t::CoedgeId c = first;
    do {
      const t::EdgeId e = t::at(b, c).edge;
      bool crosses = false;
      if (rim.valid() && e == rim) {
        const g::Circle& rc = b.circles[t::at(b, e).curve.index];
        const double cu[2] = {rp.lo.x, rp.hi.x};
        const double cv[2] = {rp.lo.y, rp.hi.y};
        for (const double u0 : cu) {
          for (const double v0 : cv) {
            const cad::math::Vec3 d = g::point_at(P, u0, v0) - rc.frame.origin;
            if (!(cad::math::length(d) < rc.radius)) {
              crosses = true;
            }
          }
        }
      } else {
        crosses = detail::overlap2(detail::edge_box_uv(b, P, e), rp);
      }
      if (crosses) {
        out.error = PlacementError::crosses_edge;
        out.index = e.index;
        return out;
      }
      c = t::at(b, c).next;
    } while (c.valid() && !(c == first));
  }

  // 5. Condition 2b: the ring's first point is inside the outer loop and in no hole. The first loop
  // of a disc passes without the polygon test: step 4 put the ring's box inside the rim circle.
  const cad::math::Point2 q = ring.edges[0].start;
  bool outer = true;
  for (t::LoopId l = t::at(b, face).first_loop; l.valid(); l = t::at(b, l).next) {
    if (outer && rim.valid()) {
      outer = false;
      continue;
    }
    const cad::math::Containment c =
        cad::math::point_in_polygon(detail::loop_polygon(b, P, l), q);
    const bool want = outer ? c == cad::math::Containment::inside
                            : c == cad::math::Containment::outside;
    if (!want) {
      out.error = PlacementError::outside_face;
      out.index = l.index;
      return out;
    }
    outer = false;
  }

  // 6. Condition 3: no other live face is near the volume the recess removes.
  const g::Vec3 up = P.normal * tol;
  const g::Vec3 down = P.normal * (through ? -(depth - tol) : -(depth + tol));
  cad::math::Box3 vol = cad::math::empty_box();
  const double us[2] = {rp.lo.x, rp.hi.x};
  const double vs[2] = {rp.lo.y, rp.hi.y};
  for (const double u : us) {
    for (const double v : vs) {
      vol = cad::math::expanded(vol, g::point_at(P, u, v) + up);
      vol = cad::math::expanded(vol, g::point_at(P, u, v) + down);
    }
  }
  // The rim's axis and the reach of the padded box along it: the largest distance of a corner of rp
  // from the rim's centre. The recess goes straight down along P.normal, so it stays inside the
  // cylinder of this radius about that axis.
  cad::math::Point3 axis_c{};
  double reach = 0.0;
  if (rim.valid()) {
    axis_c = b.circles[t::at(b, rim).curve.index].frame.origin;
    for (const double u : us) {
      for (const double v : vs) {
        const double d = cad::math::length(g::point_at(P, u, v) - axis_c);
        if (reach < d) {
          reach = d;
        }
      }
    }
  }
  for (std::size_t gi = 0; gi < b.faces.size(); ++gi) {
    if (gi == static_cast<std::size_t>(face.index)) {
      continue;
    }
    const t::FaceId other = t::make_handle<t::FaceTag>(gi);
    if (!t::at(b, other).alive) {
      continue;
    }
    if (wall.valid() && other == wall) {
      continue;
    }
    if (rim.valid() && clears_axis(b, other, axis_c, P.normal, reach, tol)) {
      continue;
    }
    if (cad::math::overlaps(detail::face_box(b, other), vol)) {
      out.error = PlacementError::too_close;
      out.index = static_cast<std::uint32_t>(gi);
      return out;
    }
  }

  // 7. Every condition holds.
  return out;
}

// check_recess with through false: the recess stops at its floor and everything under it is tested.
inline PlacementCheck check_recess(const cad::topo::Body& b, cad::topo::FaceId face,
                                   const cad::geom::Ring& ring, double depth, double tol) {
  return check_recess(b, face, ring, depth, tol, false);
}

}  // namespace cad::ops
