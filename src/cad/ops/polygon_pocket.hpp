// polygon_pocket.hpp — the pocket whose outline is a polygon through given points, the op under
//
//   op pocket "wedge" { setup top  profile polygon((30, 20), (70, 20), (50, 45))  depth 8 }
//
// (SPEC §4.2.4). It sits next to rounded_pocket, round_hole and slot_pocket in recess_op.hpp, whose
// steps it takes with the profile replaced by a list of points; add_recess (T-131) does the cutting.
//
// Part-axis inputs and the depth reference (D-012), as in recess_op.hpp. `points` are in the profile
// axes detail::profile_axes(axis): the two part axes other than the access axis, in x, y, z order, so
// points[i][0] is along the first profile axis and points[i][1] along the second, and a point is the
// same place in the part under any of the six access directions. The depth is measured from the body's
// extreme along the access direction at the time the op runs — the largest coordinate on that axis for
// + access, the smallest for - access — not from the original stock.
//
// The steps, in short. Check the tolerance, the depth and the access direction; build the ring in the
// part axes, so a polygon that cannot be built at all is reported before the body is looked at; take
// the box of the live vertices for the extreme level; find the face at that level facing along access
// that holds the first point; project every point into that face's frame and build the ring again
// there; ask check_recess whether it may be cut; cut it with add_recess on a copy.
//
// Why these steps differ from recess_op's. A polygon has no centre, so its first point is what
// detail::find_access_face is given to say which face is cut into. It has no arcs either, so the
// face's frame may point any way and recess_op's skew test is dropped; and because every point is
// projected on its own, which carries the frame's direction with it, there is no size to swap.
//
// Why the result says which way the points ran. polygon_ring keeps the first point first and, when the
// points it is given run clockwise in that frame, reverses the rest; add_recess makes the pocket's wall
// k from ring edge k. So wall k lies under the polygon's edge k (from points[k] to points[k + 1], the
// last edge closing back onto points[0]) when the points ran anticlockwise in the face's frame, and
// under its edge n - 1 - k when they ran clockwise — RecessOpResult::reversed is true in that second
// case and false in the first and on every failure. Which case it is is up to the face's own frame: a
// face whose frame mirrors the part axes turns an anticlockwise list into a clockwise one. The task
// that names the pocket's walls needs this one bit to number them in the file's order whatever the
// frame.
//
// What it does not do. A polygon that crosses an edge of the face is refused by check_recess, not
// clipped to the face. Naming the faces the cut makes, and using this op in the pocket op, are later
// tasks.
//
// The file's second op. rounded_polygon_pocket cuts the same polygon with every convex corner rounded:
// its ring comes from cad::geom::rounded_polygon_ring (T-235) instead of polygon_ring, in the part axes
// and again in the face's frame; the rest of the steps are these. Its comment is above it.
//
// Cost: as recess_op's — the face search is O(coedges of the faces it checks up to and including the
// one it finds), the two rings are polygon_ring's, and the rest is check_recess's and add_recess's.
//
// Thread safety: reads body, access, points, depth and tol only, so concurrent calls on one const body
// are safe; the result holds a copy of the body, which add_recess modified.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <span>, <utility>, <vector>, "cad/geom/plane.hpp",
// "cad/geom/polygon_ring.hpp", "cad/geom/ring2.hpp", "cad/geom/rounded_polygon_ring.hpp",
// "cad/math/box3.hpp", "cad/math/point2.hpp", "cad/math/point3.hpp", "cad/math/vec3.hpp",
// "cad/ops/face_mill.hpp", "cad/ops/pocket.hpp",
// "cad/ops/recess.hpp", "cad/ops/recess_check.hpp", "cad/ops/recess_op.hpp" and
// "cad/topo/body.hpp".
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// A pocket whose outline is the closed polygon through `points`, cut `depth` into the face reached
// along `access`. `points` are in the profile axes detail::profile_axes(axis) (D-012): points[i][0]
// along the first profile axis, points[i][1] along the second, joined in the order given with the last
// edge closing back onto points[0]. `access` must be one of the six exact axis unit vectors; `depth`
// and `tol` must be finite and > 0. The steps, the first failure ending the call:
//  1. to 3. the tolerance, the depth and the access direction, as recess_op: bad_tolerance, bad_depth,
//     bad_access.
//  4. the ring in the part axes — q[i] = {points[i][0], points[i][1]}, then cad::geom::polygon_ring(q)
//     — so a polygon that cannot be built at all is reported before the body is looked at: error ring
//     with res.ring that constructor's error.
//  5. the box of the live vertices: no_vertices when the body has none.
//  6. the level: the box's extreme along the access axis. A profile point (u, v) sits at the part point
//     whose coordinate `axis` is the level, whose coordinate ab[0] is u and whose coordinate ab[1] is v
//     (ab = detail::profile_axes(axis)).
//  7. the face cut into: detail::find_access_face(body, access, the part point of points[0], tol). A
//     polygon has no centre, so its first point says which face. no_face unless that is a valid face.
//  8. no skew test: a polygon has no arcs, so the face's frame may point any way.
//  9. the ring in the face's frame: with P the face's plane, uv = cad::geom::project(P, the part point
//     of points[i]) and q[i] = {uv[0], uv[1]} for every i, then cad::geom::polygon_ring(q): error ring
//     with res.ring that constructor's error and res.face the face found. a2 is then the sum
//     polygon_ring itself takes its direction from: 0.0, plus cad::geom::detail::orient2(q[0], q[i],
//     q[i + 1]) for i = 1 to n - 2 in order.
// 10. check_recess on that placement: error placement with res.placement and res.face.
// 11. add_recess on a copy of the body, so a failure leaves the input body alone: error build with
//     res.build and res.face.
// On success error == none, body the body after the cut, face the face cut into, topo the entities
// add_recess made, and reversed whether the points ran clockwise in the face's frame (a2 < 0) — see the
// file header for what that is for. Every failure leaves reversed false. Cost and thread safety: the
// file header.
inline RecessOpResult polygon_pocket(const cad::topo::Body& body, cad::math::Vec3 access,
                                     std::span<const std::array<double, 2>> points, double depth,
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
  // 4. the ring in the part axes, so a bad profile is reported before any lookup.
  std::vector<m::Point2> q(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    q[i] = m::Point2{points[i][0], points[i][1]};
  }
  g::RingResult rr = g::polygon_ring(q);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    return res;
  }
  // 5. the box of the live vertices.
  m::Box3 box{};
  for (const t::Vertex& v : body.vertices) {
    if (v.alive)
      box = m::expanded(box, v.point);
  }
  if (m::is_empty(box)) {
    res.error = RecessOpError::no_vertices;
    return res;
  }
  // 6. the level the profile sits at, and the part point of a profile point (u, v).
  const std::array<std::uint8_t, 2> ab = detail::profile_axes(axis);
  const double level = positive ? *coord(box.hi, axis) : *coord(box.lo, axis);
  auto part_point = [&](std::array<double, 2> uv) {
    m::Point3 p{0.0, 0.0, 0.0};
    *coord(p, axis) = level;
    *coord(p, ab[0]) = uv[0];
    *coord(p, ab[1]) = uv[1];
    return p;
  };
  // 7. the face cut into. A polygon has no centre, so its first point says which face.
  const m::Point3 p0 = part_point(points[0]);
  const t::FaceId f = detail::find_access_face(body, access, p0, tol);
  if (!f.valid()) {
    res.error = RecessOpError::no_face;
    return res;
  }
  // 8. no skew test: a polygon has no arcs, so the face's frame may point any way.
  const g::Plane P = body.planes[t::at(body, f).surface.index];
  // 9. the ring in the face's frame, each point projected on its own, and the signed area the ring
  // takes its direction from.
  for (std::size_t i = 0; i < points.size(); ++i) {
    const std::array<double, 2> uv = g::project(P, part_point(points[i]));
    q[i] = m::Point2{uv[0], uv[1]};
  }
  rr = g::polygon_ring(q);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    res.face = f;
    return res;
  }
  const std::size_t n = q.size();
  double a2 = 0.0;
  for (std::size_t i = 1; i + 1 < n; ++i) {
    a2 = a2 + g::detail::orient2(q[0], q[i], q[i + 1]);
  }
  // 10. may it be cut there?
  const PlacementCheck pc = check_recess(body, f, rr.ring, depth, tol);
  if (pc.error != PlacementError::none) {
    res.error = RecessOpError::placement;
    res.placement = pc;
    res.face = f;
    return res;
  }
  // 11. the cut, on a copy so a failure leaves the input body alone.
  t::Body copy = body;
  const RecessBuild rb = add_recess(copy, f, rr.ring, depth);
  if (rb.error != RecessError::none) {
    res.error = RecessOpError::build;
    res.build = rb.error;
    res.face = f;
    return res;
  }
  res.body = std::move(copy);
  res.face = f;
  res.topo = rb.topo;
  res.reversed = a2 < 0.0;
  return res;
}

// A pocket whose outline is the closed polygon through `points` with every convex corner rounded with
// `radius`, cut `depth` into the face reached along `access`. It does exactly the steps of
// polygon_pocket above, in the same order with the same errors, with two differences: step 4 builds its
// ring with cad::geom::rounded_polygon_ring(q, radius) instead of polygon_ring(q), q being the profile
// points, and step 9 does the same with q in the face's frame. Everything else is shared with
// polygon_pocket: the checks of tol, depth and access come first; a ring error is error ring with
// res.ring that constructor's error; a2 and `reversed` are computed from the projected points q, not
// from the rounded ring; check_recess and add_recess get the rounded ring.
//
// `radius` is in the same length unit as the points and is not checked here: rounded_polygon_ring
// checks it. A radius that is not finite or not > 0 gives ring / bad_radius, and a radius too large for
// the polygon — one that leaves no positive length of side between the tangent points of its two end
// corners — gives ring / too_round. The polygon's own errors come before the radius' because
// rounded_polygon_ring reports them first.
//
// Why no skew test is needed although the ring now has arcs: the ring is built from the points already
// projected into the face's own frame, so the arcs are made in that frame directly.
//
// The walls follow the ring's edges: for each corner of the ring in order, the arc of a convex corner
// (a cylinder wall) and then the side that leaves it (a planar wall); a reflex corner gives only its
// side. The ring starts at the file's first point. `reversed` means the same as for polygon_pocket.
// Cost and thread safety: as polygon_pocket.
inline RecessOpResult rounded_polygon_pocket(const cad::topo::Body& body, cad::math::Vec3 access,
                                            std::span<const std::array<double, 2>> points, double depth,
                                            double radius, double tol) {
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
  // 4. the rounded ring in the part axes, so a bad profile is reported before any lookup.
  std::vector<m::Point2> q(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    q[i] = m::Point2{points[i][0], points[i][1]};
  }
  g::RingResult rr = g::rounded_polygon_ring(q, radius);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    return res;
  }
  // 5. the box of the live vertices.
  m::Box3 box{};
  for (const t::Vertex& v : body.vertices) {
    if (v.alive)
      box = m::expanded(box, v.point);
  }
  if (m::is_empty(box)) {
    res.error = RecessOpError::no_vertices;
    return res;
  }
  // 6. the level the profile sits at, and the part point of a profile point (u, v).
  const std::array<std::uint8_t, 2> ab = detail::profile_axes(axis);
  const double level = positive ? *coord(box.hi, axis) : *coord(box.lo, axis);
  auto part_point = [&](std::array<double, 2> uv) {
    m::Point3 p{0.0, 0.0, 0.0};
    *coord(p, axis) = level;
    *coord(p, ab[0]) = uv[0];
    *coord(p, ab[1]) = uv[1];
    return p;
  };
  // 7. the face cut into. A polygon has no centre, so its first point says which face.
  const m::Point3 p0 = part_point(points[0]);
  const t::FaceId f = detail::find_access_face(body, access, p0, tol);
  if (!f.valid()) {
    res.error = RecessOpError::no_face;
    return res;
  }
  // 8. no skew test: the ring is built in the face's own frame, so its arcs are too.
  const g::Plane P = body.planes[t::at(body, f).surface.index];
  // 9. the rounded ring in the face's frame, each point projected on its own, and the signed area the
  // ring's direction is taken from — that of the points, not of the rounded ring.
  for (std::size_t i = 0; i < points.size(); ++i) {
    const std::array<double, 2> uv = g::project(P, part_point(points[i]));
    q[i] = m::Point2{uv[0], uv[1]};
  }
  rr = g::rounded_polygon_ring(q, radius);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    res.face = f;
    return res;
  }
  const std::size_t n = q.size();
  double a2 = 0.0;
  for (std::size_t i = 1; i + 1 < n; ++i) {
    a2 = a2 + g::detail::orient2(q[0], q[i], q[i + 1]);
  }
  // 10. may it be cut there?
  const PlacementCheck pc = check_recess(body, f, rr.ring, depth, tol);
  if (pc.error != PlacementError::none) {
    res.error = RecessOpError::placement;
    res.placement = pc;
    res.face = f;
    return res;
  }
  // 11. the cut, on a copy so a failure leaves the input body alone.
  t::Body copy = body;
  const RecessBuild rb = add_recess(copy, f, rr.ring, depth);
  if (rb.error != RecessError::none) {
    res.error = RecessOpError::build;
    res.build = rb.error;
    res.face = f;
    return res;
  }
  res.body = std::move(copy);
  res.face = f;
  res.topo = rb.topo;
  res.reversed = a2 < 0.0;
  return res;
}

}  // namespace cad::ops
