// cad/ops/extrude_outline.hpp -- extrudes a sketch outline of lines and arcs off a coordinate plane
// and names every face of the solid by the outline's edges.
//
// The pieces are outline_ring (the closed profile of an outline of lines and arcs, run anticlockwise)
// and make_ring_prism (the solid over a ring lying on any plane). This joins them and does the naming.
// It is extrude_rounded_polygon.hpp with outline_ring in place of filleted_polygon_ring and a simpler
// naming loop; that file is for a polygon whose corners are rounded, this one for a sketch outline
// whose arcs are edges of their own. Wiring it into `op extrude` is a later task.
//
//     e = line from (0,0), arc to (40,0) about (40,10) anticlockwise, line to (40,20), line to (0,20)
//     // a 40 x 20 rectangle whose right side is a half circle bulging out; the arc is edge 2
//     extrude_outline(e, 2, 2.5, 5.0, 1e-6).roles
//     // end start side[1] side[2] side[3] side[4]
//
// (u, v) is the sketch coordinate, the same as for extrude_rounded_polygon: the part point is
// {offset, u, v} on axis 0 (the YZ plane), {u, offset, v} on axis 1 (XZ) and {u, v, offset} on
// axis 2 (XY). Only axis 1 swaps them: make_ring_prism needs a right-handed frame whose normal is
// +axis, and the frame whose normal is +Y runs Z then X, so on XZ the ring's x is v and its y is u.
// That swap mirrors the plane, so it also flips every arc's turn: an arc that turns anticlockwise in
// (u, v) turns clockwise in ring coordinates, and the two together are what keeps the ring over the
// same points as the sketch. A line has no turn, and its center is never read.
//
// Faces are named by the outline's edges, not by the ring's order, because the same outline listed
// the other way round, or on XZ where the swap mirrors it, must give every face the same name.
// outline_ring keeps the first point first and reports whether it turned the list round: when
// reversed is true, ring edge i is edge n - 1 - i of the given list walked backwards, so the name
// below is side[k + 1] with k = n - 1 - i, and the two rules give the same face the same name.
//
// One role kind covers both edge kinds: an edge of a sketch is e<k> whether it is a line or an arc
// (D-055), so the face over it is side[k] either way -- a plane under a line, a cylinder under an
// arc. There is no corner[p]: a sketch has no rounded corners of its own, its arcs are edges.
// A clockwise arc in an anticlockwise ring -- a dent, where material is lost -- gets a reversed
// cylinder face; make_ring_prism already marks it (D-020).
//
// A ring of 2 edges (a D shape: a line and an arc, or two arcs) is built: make_ring_prism takes two
// edges when one is an arc (T-397) and refuses two lines, a reason this function only passes on.
//
// Face order: end (at offset + height, facing +axis), start (in the profile plane, facing -axis),
// then the side over ring edge i for i = 0 .. n - 1 -- one face per outline edge.
// Cost: outline_ring's O(n) checks and O(n) ring, its edges walked twice when the outline runs
// clockwise, then make_ring_prism over the ring.
// Thread safety: builds and returns new values, reads no shared state.
//
// D-056 (point 4: an outline of lines and arcs extruded from a coordinate plane, every face named by
// the file's edge), D-055 (a sketch edge is e<k> whatever its kind), D-020 (a dent is a reversed
// cylinder), D-004 (the checks and the coordinate swap run in the fixed order written here).

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/geom/outline_ring.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// The result of extrude_outline. On success error == none, body is the solid and roles has one name
// per face; otherwise body and roles are empty. ring and prism carry the lower call's reason when
// error names that call, and are none otherwise.
struct ExtrudeOutlineResult {
  ExtrudeError error = ExtrudeError::none;
  cad::geom::RingError ring = cad::geom::RingError::none;
  RingPrismError prism = RingPrismError::none;
  cad::topo::Body body;
  std::vector<std::string> roles;
};

// Builds the solid of a sketch outline of lines and arcs extruded from a coordinate plane.
// edges[k] is the outline's edge k in loop order, each running from its start to the next edge's
// start (the last back to the first) and an arc turning about its own center the way it was walked,
// all in mm in the sketch's (u, v); axis is 0 (YZ), 1 (XZ) or 2 (XY); offset is the plane's coordinate
// in mm; height is the extrusion length in mm; tol is the tolerance in mm used for the ring and the
// prism. The checks run in this order and the first failure ends the call: tol, axis, offset, height
// (finite and > 0 -- a height above 0 but not above tol is the prism's bad_height), the ring
// (ExtrudeError::ring) and the prism (ExtrudeError::prism). Returns the solid and one role per face:
// end, start, then side[k + 1] for the face over outline edge k, whether that edge is a line or an
// arc; the file header explains the naming when the ring had to be turned round.
inline ExtrudeOutlineResult extrude_outline(std::span<const cad::geom::OutlineEdge> edges,
                                            std::uint8_t axis, double offset, double height,
                                            double tol) {
  ExtrudeOutlineResult out;
  if (!(std::isfinite(tol) && tol > 0.0)) {
    out.error = ExtrudeError::bad_tolerance;
    return out;
  }
  if (axis > 2) {
    out.error = ExtrudeError::bad_axis;
    return out;
  }
  if (!std::isfinite(offset)) {
    out.error = ExtrudeError::bad_offset;
    return out;
  }
  if (!(std::isfinite(height) && height > 0.0)) {
    out.error = ExtrudeError::bad_height;
    return out;
  }

  const std::size_t n = edges.size();

  // Ring coordinates: (u, v), swapped on XZ where the frame with normal +Y runs Z then X. The swap
  // mirrors the plane, so every arc's turn is flipped with it.
  std::vector<cad::geom::OutlineEdge> q(edges.begin(), edges.end());
  if (axis == 1) {
    for (cad::geom::OutlineEdge& e : q) {
      std::swap(e.start.x, e.start.y);
      std::swap(e.center.x, e.center.y);
      e.ccw = !e.ccw;
    }
  }

  const cad::geom::OutlineRing rr = cad::geom::outline_ring(q, tol);
  if (rr.error != cad::geom::RingError::none) {
    out.error = ExtrudeError::ring;
    out.ring = rr.error;
    return out;
  }

  cad::geom::Plane base;
  if (axis == 0) {
    base = cad::geom::Plane{
        {offset, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
  } else if (axis == 1) {
    base = cad::geom::Plane{
        {0.0, offset, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
  } else {
    base = cad::geom::Plane{
        {0.0, 0.0, offset}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
  }

  RingPrismBuild pb = make_ring_prism(rr.ring, base, height, tol);
  if (pb.error != RingPrismError::none) {
    out.error = ExtrudeError::prism;
    out.prism = pb.error;
    return out;
  }

  // One name per face, in the prism's face order. Ring edge i sits on outline edge i when the ring
  // ran the outline forwards and on outline edge n - 1 - i when it ran it backwards.
  out.roles.reserve(2 + n);
  out.roles.push_back("end");
  out.roles.push_back("start");
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t k = rr.reversed ? (n - 1 - i) : i;
    out.roles.push_back("side[" + std::to_string(k + 1) + "]");
  }

  out.body = std::move(pb.body);
  return out;
}

}  // namespace cad::ops
