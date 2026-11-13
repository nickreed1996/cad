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
// face: a circle edge contributes the box of its whole circle, whatever part of it the edge is, so an
// edge whose box meets the padded ring is refused even when the arc itself misses it. Condition 2b
// tests one point of the ring (its first start point) against each loop. Condition 3 compares the
// recess box against the 3D box of every other live face, built from the whole circle of each circle
// edge and the two vertices of each other edge, so a face is refused even when only the part of it
// outside the box would be safe.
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
// of its vertices.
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

#include "cad/geom/bounds.hpp"
#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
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

// The box of edge e in plane p's (u, v). A circle edge (curve.kind == circle, and the curve in
// range) gives its whole circle: m - (r, r) .. m + (r, r), with m = (u, v) of the circle's
// frame.origin and r its radius. Conservative: the whole circle whatever part of it the edge is, so
// an edge that only covers a small arc still refuses a ring near any part of that circle. Any other
// edge gives the box of the (u, v) of its two vertices: lo the smaller and hi the larger of each
// coordinate, the box of the straight segment between them. (u, v) of a point q is g::project(p, q).
inline cad::geom::Box2 edge_box_uv(const cad::topo::Body& b, const cad::geom::Plane& p,
                                   cad::topo::EdgeId e) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  const t::Edge& ed = t::at(b, e);
  if (ed.curve.kind == t::CurveKind::circle && t::in_range(b, ed.curve)) {
    const g::Circle& c = b.circles[ed.curve.index];
    const std::array<double, 2> m = g::project(p, c.frame.origin);
    const double r = c.radius;
    return {cad::math::Point2{m[0] - r, m[1] - r}, cad::math::Point2{m[0] + r, m[1] + r}};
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
// along next) and each coedge of it (from first along next), a circle edge merges g::box of its
// circle, any other edge expands the box by the points of its v0 and v1. Conservative: the whole
// circle, and a curved edge is bounded only by its two vertices, so a face is refused even when the
// part of it inside the recess box would be left alone. A face with no coedge keeps the empty box.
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
        out = cad::math::merged(out, cad::geom::box(b.circles[ed.curve.index]));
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

}  // namespace detail

// May ring be cut depth deep into face of body b, with tolerance tol? Returns the first failure in
// the fixed order below and where it is, or none when every condition of recess.md holds.
// Preconditions: b passes check_topology (its loops are rings) and the edges of face lie in its
// plane. Steps, the first failure ending the call with the index given:
//   1. bad_face (face not in range or not alive), not_planar (its surface is not a plane in range),
//      reversed_face, bad_tolerance (tol not finite and > 0), bad_depth (depth not finite and > 0),
//      bad_ring (no edges, or one edge whose arc is false).
//   2. Condition 1. For k = 0 .. m-1 (m = ring.edges.size()): s = the edge's radius for an arc, else
//      the length from edges[k].start to edges[(k + 1) % m].start; small_edge with index k unless
//      s > tol.
//   3. P = the face's plane; rb = g::ring_box(ring); rp = rb padded by tol on all four sides.
//   4. Condition 2a. For each loop of the face in list order (first_loop along next) and each coedge
//      of it: crosses_edge with the coedge's edge index if detail::edge_box_uv meets rp.
//   5. Condition 2b. p = edges[0].start. For each loop in list order, point_in_polygon against
//      detail::loop_polygon: the first loop must give inside, every other loop outside; otherwise
//      outside_face with that loop's index.
//   6. Condition 3. box = the empty Box3 expanded by point_at(P, u, v) + P.normal * tol and
//      + P.normal * (-(depth + tol)) for u in {rp.lo.x, rp.hi.x} and v in {rp.lo.y, rp.hi.y}. For
//      each face index g = 0, 1, ... in order, skipping the face itself and dead faces: too_close
//      with index g if cad::math::overlaps(detail::face_box(b, g), box).
//   7. none.
// Reads b only, so concurrent calls on a shared body are safe.
inline PlacementCheck check_recess(const cad::topo::Body& b, cad::topo::FaceId face,
                                   const cad::geom::Ring& ring, double depth, double tol) {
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

  // 4. Condition 2a: the padded ring box meets no edge of the face.
  for (t::LoopId l = t::at(b, face).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId first = t::at(b, l).first;
    if (!first.valid()) {
      continue;
    }
    t::CoedgeId c = first;
    do {
      const t::EdgeId e = t::at(b, c).edge;
      if (detail::overlap2(detail::edge_box_uv(b, P, e), rp)) {
        out.error = PlacementError::crosses_edge;
        out.index = e.index;
        return out;
      }
      c = t::at(b, c).next;
    } while (c.valid() && !(c == first));
  }

  // 5. Condition 2b: the ring's first point is inside the outer loop and in no hole.
  const cad::math::Point2 q = ring.edges[0].start;
  bool outer = true;
  for (t::LoopId l = t::at(b, face).first_loop; l.valid(); l = t::at(b, l).next) {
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
  const g::Vec3 down = P.normal * (-(depth + tol));
  cad::math::Box3 vol = cad::math::empty_box();
  const double us[2] = {rp.lo.x, rp.hi.x};
  const double vs[2] = {rp.lo.y, rp.hi.y};
  for (const double u : us) {
    for (const double v : vs) {
      vol = cad::math::expanded(vol, g::point_at(P, u, v) + up);
      vol = cad::math::expanded(vol, g::point_at(P, u, v) + down);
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
    if (cad::math::overlaps(detail::face_box(b, other), vol)) {
      out.error = PlacementError::too_close;
      out.index = static_cast<std::uint32_t>(gi);
      return out;
    }
  }

  // 7. Every condition holds.
  return out;
}

}  // namespace cad::ops
