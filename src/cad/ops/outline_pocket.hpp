// outline_pocket.hpp — the pocket whose outline is a sketch's loop of lines and arcs, the op of
// D-056 point 5. It sits next to polygon_pocket and takes its steps with the list of points replaced by
// the outline's edges as cad::geom::outline_ring (T-395) reads them, and cut with add_recess (T-131):
//
//   setup top { access +Z }
//   op pocket "slot" { profile sketch("slot_loop")  depth 8 }   — a slot, a D shape, rounded ends
//
// Using it in `op pocket` is a later task; so is reading the statement the outline comes from.
//
// Part-axis inputs and the depth reference (D-012), as in polygon_pocket. `edges` are in the profile
// axes detail::profile_axes(axis): an edge's start and an arc's center have x along the first profile
// axis and y along the second, so the outline is the same place in the part under any of the six access
// directions. The depth is measured from the body's extreme along the access direction at the time the
// op runs — the largest coordinate on that axis for + access, the smallest for - access — not from the
// original stock.
//
// The steps, in short. Check the tolerance, the depth and the access direction; build the ring in the
// part axes, so an outline that cannot be built at all is reported before the body is looked at; refuse
// an outline with an arc that turns into the pocket; take the box of the live vertices for the extreme
// level; find the face at that level facing along access that holds the first edge's start; project
// every point into that face's frame and build the ring again there; ask check_recess whether it may be
// cut; cut it with add_recess on a copy.
//
// Why an arc that turns into the pocket is refused (D-056 point 5). add_recess makes an arc's wall a
// reversed cylinder with the pocket inside it, which is right for an arc that bulges out of the pocket
// and wrong for one that turns into it: that needs the other cylinder sense and the other circle
// direction, which add_recess does not make. In the anticlockwise ring such an arc is the clockwise
// one, with t1 < t0 (D-020), so it is named — clockwise_arc — rather than cut wrong. The check is made
// on the part-axes ring, before the body is looked at: whether an arc bulges in or out does not depend
// on the face, and an outline the op can never cut should say so first.
//
// Why no skew test. Each point is projected into the face's frame on its own, as in polygon_pocket, so
// the projection carries the frame's direction with it and the frame may point any way. What a frame
// can still do is mirror the profile axes, which turns every arc's direction round; the determinant of
// the two projected profile directions says when it does, and every arc's direction is flipped then.
// Flipping is a bit, not an angle: recomputing one with std::cos and std::sin would agree only within a
// tolerance (D-004).
//
// Why the result says which way the edges ran. reversed is outline_ring's bit for the ring in the face's
// frame: wall k of the cut lies under the outline's edge (reversed ? n - 1 - k : k), which is all the
// task that names the pocket's walls by the sketch's loop needs (polygon_roles reads only this bit). A
// face whose frame mirrors the profile axes turns an anticlockwise outline into a clockwise one, so
// which case it is is up to the face. reversed is false on every failure.
//
// What it does not do. An outline with an arc that turns into the pocket is refused, not cut with the
// other cylinder sense. An outline that crosses an edge of the face is refused by check_recess, not
// clipped to the face. Naming the faces the cut makes, and using this op in the pocket op, are later
// tasks.
//
// Cost: as polygon_pocket's — the face search is O(coedges of the faces it checks up to and including
// the one it finds), the two rings are outline_ring's (O(n^2) each for the crossing test, n the number
// of edges), and the rest is check_recess's and add_recess's.
//
// Thread safety: reads body, access, edges, depth and tol only, so concurrent calls on one const body
// are safe; the result holds a copy of the body, which add_recess modified.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <span>, <utility>, <vector>,
// "cad/geom/outline_ring.hpp", "cad/geom/plane.hpp", "cad/geom/ring2.hpp", "cad/math/box3.hpp",
// "cad/math/point2.hpp", "cad/math/point3.hpp", "cad/math/vec3.hpp", "cad/ops/recess.hpp",
// "cad/ops/recess_check.hpp", "cad/ops/recess_op.hpp" and "cad/topo/body.hpp".
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/geom/outline_ring.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// A pocket whose outline is the closed outline of `edges`, cut `depth` into the face reached along
// `access`. `edges` are in the profile axes detail::profile_axes(axis) (D-012), as polygon_pocket's
// points are: an edge runs from its start to the next edge's start, the last back to the first, an arc
// turning about its center the way it was walked, with x along the first profile axis and y along the
// second. `access` must be one of the six exact axis unit vectors; `depth` and `tol` must be finite and
// > 0. The steps, the first failure ending the call:
//  1. to 3. the tolerance, the depth and the access direction, as polygon_pocket: bad_tolerance,
//     bad_depth, bad_access.
//  4. the ring in the part axes — cad::geom::outline_ring(edges, tol) — so an outline that cannot be
//     built at all is reported before the body is looked at: error ring with res.ring that
//     constructor's error.
//  5. clockwise_arc when any edge of that ring is an arc with t1 < t0: in the anticlockwise ring that
//     arc turns into the pocket, and add_recess has no wall for it. Both this and step 4 come before
//     the body is looked at.
//  6. the box of the live vertices: no_vertices when the body has none.
//  7. the level: the box's extreme along the access axis. A profile point (u, v) sits at the part point
//     whose coordinate `axis` is the level, whose coordinate ab[0] is u and whose coordinate ab[1] is v
//     (ab = detail::profile_axes(axis)).
//  8. the face cut into: detail::find_access_face(body, access, the part point of edges[0].start, tol).
//     An outline has no centre, so its first edge's start says which face. no_face unless that is a
//     valid face.
//  9. with P the face's plane, o, eu and ev the projections of the part points of (0, 0), (1, 0) and
//     (0, 1), and det = (eu[0] - o[0]) * (ev[1] - o[1]) - (eu[1] - o[1]) * (ev[0] - o[0]): mirrored is
//     det < 0, the case where the face's frame sees the profile axes mirrored.
// 10. the edges in the face's frame: a copy of edges with every start and every arc's center the
//     projection of its part point, and every arc's ccw flipped when mirrored; then
//     cad::geom::outline_ring of that copy: error ring with res.ring that constructor's error and
//     res.face the face found.
// 11. check_recess on that placement: error placement with res.placement and res.face.
// 12. add_recess on a copy of the body, so a failure leaves the input body alone: error build with
//     res.build and res.face.
// On success error == none, body the body after the cut, face the face cut into, topo the entities
// add_recess made, and reversed whether that ring was made from the outline turned round — see the file
// header for what that is for. Every failure leaves reversed false. Cost and thread safety: the file
// header.
inline RecessOpResult outline_pocket(const cad::topo::Body& body, cad::math::Vec3 access,
                                     std::span<const cad::geom::OutlineEdge> edges, double depth,
                                     double tol) {
  namespace g = cad::geom;
  namespace m = cad::math;
  namespace t = cad::topo;
  RecessOpResult res;

  // 1. the tolerance.
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    res.error = RecessOpError::bad_tolerance;
    return res;
  }
  // 2. the depth.
  if (!std::isfinite(depth) || !(depth > 0.0)) {
    res.error = RecessOpError::bad_depth;
    return res;
  }
  // 3. the access direction.
  std::uint8_t axis = 0;
  bool positive = false;
  if (!detail::access_axis(access, axis, positive)) {
    res.error = RecessOpError::bad_access;
    return res;
  }
  // Coordinate k of a point (0 x, 1 y, 2 z).
  auto coord = [](m::Point3& q, std::uint8_t k) -> double* {
    switch (k) {
    case 0u:
      return &q.x;
    case 1u:
      return &q.y;
    default:
      return &q.z;
    }
  };
  // 4. the ring in the part axes, so a bad outline is reported before any lookup.
  const g::OutlineRing pr = g::outline_ring(edges, tol);
  if (pr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = pr.error;
    return res;
  }
  // 5. an arc that turns into the pocket, which add_recess cannot cut (file header).
  for (const g::RingEdge& e : pr.ring.edges) {
    if (e.arc && e.t1 < e.t0) {
      res.error = RecessOpError::clockwise_arc;
      return res;
    }
  }
  // 6. the box of the live vertices.
  m::Box3 box{};
  for (const t::Vertex& v : body.vertices) {
    if (v.alive)
      box = m::expanded(box, v.point);
  }
  if (m::is_empty(box)) {
    res.error = RecessOpError::no_vertices;
    return res;
  }
  // 7. the level the profile sits at, and the part point of a profile point (u, v).
  const std::array<std::uint8_t, 2> ab = detail::profile_axes(axis);
  const double level = positive ? *coord(box.hi, axis) : *coord(box.lo, axis);
  auto part_point = [&](double u, double v) {
    m::Point3 p{0.0, 0.0, 0.0};
    *coord(p, axis) = level;
    *coord(p, ab[0]) = u;
    *coord(p, ab[1]) = v;
    return p;
  };
  // 8. the face cut into. An outline has no centre, so its first edge's start says which face.
  const m::Point3 p0 = part_point(edges[0].start.x, edges[0].start.y);
  const t::FaceId f = detail::find_access_face(body, access, p0, tol);
  if (!f.valid()) {
    res.error = RecessOpError::no_face;
    return res;
  }
  const g::Plane P = body.planes[t::at(body, f).surface.index];
  // The profile point (u, v) in the face's frame.
  auto face_uv = [&](m::Point2 p) {
    const std::array<double, 2> uv = g::project(P, part_point(p.x, p.y));
    return m::Point2{uv[0], uv[1]};
  };
  // 9. whether the face's frame sees the profile axes mirrored.
  const m::Point2 o = face_uv(m::Point2{0.0, 0.0});
  const m::Point2 eu = face_uv(m::Point2{1.0, 0.0});
  const m::Point2 ev = face_uv(m::Point2{0.0, 1.0});
  const double det = (eu.x - o.x) * (ev.y - o.y) - (eu.y - o.y) * (ev.x - o.x);
  const bool mirrored = det < 0.0;
  // 10. the edges in the face's frame, every point projected on its own, and every arc's direction
  // turned round when the frame mirrors the profile axes.
  std::vector<g::OutlineEdge> q(edges.begin(), edges.end());
  for (std::size_t i = 0; i < q.size(); ++i) {
    q[i].start = face_uv(edges[i].start);
    if (edges[i].arc) {
      q[i].center = face_uv(edges[i].center);
      if (mirrored)
        q[i].ccw = !edges[i].ccw;
    }
  }
  const g::OutlineRing fr = g::outline_ring(q, tol);
  if (fr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = fr.error;
    res.face = f;
    return res;
  }
  // 11. may it be cut there?
  const PlacementCheck pc = check_recess(body, f, fr.ring, depth, tol);
  if (pc.error != PlacementError::none) {
    res.error = RecessOpError::placement;
    res.placement = pc;
    res.face = f;
    return res;
  }
  // 12. the cut, on a copy so a failure leaves the input body alone.
  t::Body copy = body;
  const RecessBuild rb = add_recess(copy, f, fr.ring, depth);
  if (rb.error != RecessError::none) {
    res.error = RecessOpError::build;
    res.build = rb.error;
    res.face = f;
    return res;
  }
  // 13. success.
  res.body = std::move(copy);
  res.face = f;
  res.topo = rb.topo;
  res.reversed = fr.reversed;
  return res;
}

}  // namespace cad::ops
