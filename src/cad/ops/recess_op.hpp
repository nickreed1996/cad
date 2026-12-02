// recess_op.hpp — rounded_pocket, round_hole and slot_pocket: three ops built on the recess headers
// (docs/algorithms/recess.md "Ops on top") and cut with add_recess (T-131).
//
//   setup top { access +Z }
//   op rounded_pocket "cable_slot" { profile rect(center: (50, 30), size: (40, 12)) corner_radius 3
//                                    depth 8 }        — the pocket of SPEC §0 and §4.1
//   op round_hole "mount[k]" { center ... radius 2.1 depth 10 }  — the M5x0.8 tap-drill holes
//   op pocket "stop_slot" { profile slot(center: (50, 30), size: (40, 12)) depth 8 }  — slot_pocket
//
// Part-axis inputs and the depth reference (D-012), as in pocket.hpp (T-125). `center` and `size` are
// in the profile axes detail::profile_axes(axis): the two part axes other than the access axis, in x,
// y, z order, so ±Z gives (x, y), ±Y gives (x, z) and ±X gives (y, z), and center: (50, 30) is x = 50,
// y = 30 under any of the six directions. The depth is measured from the body's extreme along the
// access direction at the time the op runs — the largest coordinate on that axis for + access, the
// smallest for - access — not from the original stock.
//
// How the face is found, and why it is deterministic. The op cuts the face at that extreme whose
// outward direction is the access direction and whose region holds the profile's center, so
// detail::find_access_face takes the first face index f = 0, 1, ... that is alive, not reversed, on a
// plane in range, whose plane normal equals access exactly in x, y and z, and that lies within tol of
// the extreme level. That face's region holds the center when the face's first loop holds it and every
// other loop does not. A loop that is one coedge on a closed circle edge is judged by the distance from
// the center to that circle's center, because the polygon of that loop's vertices is a single point,
// which could hold nothing; every other loop is judged by the projection of the center into the face's
// (u, v) against the polygon of its vertices. Judging a circle loop by its circle is what finds the end
// of a round boss as an access face — the center of a hole into the end of a cylinder lies in the disc
// there — and what sees the opening of a round hole as a hole of the face it opens, so a center inside
// that opening no longer qualifies the face. Each test is exact rather than tolerance-based except the
// distance to the plane, which takes tol: an approximate normal or region test could pick one of two
// neighbouring faces depending on rounding, and the same part file would cut a different face in a
// different build (D-004). The circle test compares a computed distance with the radius with < and >,
// with no tolerance, so a center within rounding of a rim is decided by rounding. That is acceptable
// because the placement check refuses any recess that close to an edge anyway. First in
// index order fixes the choice when several faces qualify.
//
// Why the ring is built twice. Once in the part axes before any lookup, so a profile that cannot be
// built at all (a bad center, size or radius) is reported as ring without depending on the body; then
// again in the found face's own frame, because check_recess and add_recess take the ring in that face's
// (u, v). The two size components are swapped when the face's x direction runs along the second
// profile axis, so the profile keeps its width along the same part axis it was given for.
//
// Why the swap matters for a slot too. slot_ring takes the longer of the two size components as its
// direction, so the swap that keeps a rectangle's width along the part axis it was given for is also
// what keeps a slot pointing along the part axis it was written along, whatever the face's own frame.
//
// The through variant (D-065). round_hole_through locates the access face and builds the ring exactly
// as detail::recess_op does — same face search, same face frame, same profile axes (D-012) — so a hole
// changed from blind to through stays where it was. Only after that does it look for the exit face
// (find_exit_face), check the placement (check_through_recess) and cut (add_through_recess), the order
// D-065 gives. detail::recess_op_through takes a shape so pockets and slots can go through later
// (D-065 point 7); the round hole is the only op offered now. The cut is on a copy, as in recess_op, so
// a refusal leaves the caller's body alone.
//
// Why one enum for the three shapes. recess_op chooses between three rings, which is one choice, so
// detail::RecessShape names them; two bools would allow a fourth combination that means nothing.
// slot_pocket has no radius because a slot's ends are half circles of its width.
//
// Why a skew frame is refused instead of rotated. ring2's quarter arcs take their angles from the
// aligned axes (k * kQuarterTurn from the center), so a rotated ring would need angles computed with
// std::cos and std::sin and would agree only within a tolerance (D-004). A face whose x direction is
// not exactly along a profile axis is reported as skew_face and left to a later task.
//
// What these ops do not do yet. The holes have flat floors — the drill point of SPEC §0's mount holes
// is a later task — and corner_radius 0 is pocket (T-125), whose square corners need no cylindrical
// faces; rounded_rect_ring refuses a radius leaving the straight parts no length — slot_pocket is the
// op for that shape.
//
// Cost: the face search is O(coedges of the faces it checks up to and including the one it finds); the
// rest is check_recess's and add_recess's.
//
// Thread safety: reads body, access, center, size, radius, depth and tol only, so concurrent calls on
// one const body are safe; the result holds a copy of the body, which add_recess modified.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <utility>, <vector>, "cad/geom/plane.hpp",
// "cad/geom/ring2.hpp", "cad/geom/slot_ring.hpp", "cad/math/box3.hpp", "cad/math/point2.hpp",
// "cad/math/point3.hpp", "cad/math/point_in_polygon.hpp", "cad/math/vec2.hpp", "cad/math/vec3.hpp",
// "cad/ops/face_mill.hpp", "cad/ops/pocket.hpp", "cad/ops/recess.hpp", "cad/ops/recess_check.hpp",
// "cad/ops/recess_topology.hpp", "cad/ops/through_check.hpp", "cad/ops/through_exit.hpp",
// "cad/ops/through_recess.hpp", "cad/topo/body.hpp" and "cad/topo/geometry.hpp".
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/slot_ring.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/ops/through_check.hpp"
#include "cad/ops/through_exit.hpp"
#include "cad/ops/through_recess.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why a recess op stopped. none on success.
enum class RecessOpError : std::uint8_t {
  none,
  bad_tolerance,  // tol not finite and > 0
  bad_depth,      // depth not finite and > 0
  bad_access,     // not one of the six exact axis unit vectors (detail::access_axis)
  ring,           // the ring cannot be made (ring = its RingError)
  no_vertices,    // the body has no live vertex
  no_face,        // no face at the extreme facing along access holds the profile's center
  skew_face,      // that face's x direction is not exactly along a profile axis
  placement,      // check_recess refused (placement = its result)
  build,          // add_recess failed (build = its error); not expected after the checks
  clockwise_arc,  // outline_pocket: the anticlockwise ring has a clockwise arc (a bump into the pocket)
  no_exit,            // through: no face for the hole to come out of (find_exit_face found none)
  through_placement,  // through: check_through_recess refused (through = its result)
  through_build,      // through: add_through_recess failed (through_build = its error)
};

// On success error == none, body the body after the cut, face the face cut into, topo the entities
// add_recess made. On failure body and topo are empty; face is the face found (default if none was);
// ring, placement or build hold the error of that step (defaults otherwise); reversed false.
// recess_op_through sets no error before its step 10 that names through: through, through_build, exit
// and depth stay at their defaults there.
struct RecessOpResult {
  RecessOpError error = RecessOpError::none;
  cad::topo::Body body;
  cad::topo::FaceId face{};
  RecessTopology topo;
  cad::geom::RingError ring = cad::geom::RingError::none;
  PlacementCheck placement{};
  RecessError build = RecessError::none;
  bool reversed = false;  // polygon_pocket only: the face's frame saw the points clockwise (see there)
  ThroughCheck through{};                           // through_placement's detail
  ThroughError through_build = ThroughError::none;  // through_build's detail
  cad::topo::FaceId exit{};                         // through: the exit face (when found)
  double depth = 0.0;                               // through: the distance to it (when found)
};

namespace detail {

// The edge of loop l when the loop is ONE coedge on a closed circle edge: a disc's rim, or a round
// hole's opening. Invalid otherwise.
inline cad::topo::EdgeId circle_loop_edge(const cad::topo::Body& b, cad::topo::LoopId l) {
  namespace t = cad::topo;
  const t::CoedgeId c = t::at(b, l).first;
  if (!c.valid() || !(t::at(b, c).next == c))
    return t::EdgeId{};
  const t::EdgeId e = t::at(b, c).edge;
  const t::Edge& ed = t::at(b, e);
  if (!(ed.v0 == ed.v1) || ed.curve.kind != t::CurveKind::circle || !t::in_range(b, ed.curve))
    return t::EdgeId{};
  return e;
}

// The first face index f = 0, 1, ... with: alive, not reversed, surface a plane in range, the plane's
// normal exactly equal to access in x, y and z, |dot(p - plane.origin, plane.normal)| <= tol, and with
// q = (u, v) of g::project(plane, p), every loop holding p: a loop of one closed circle edge when
// detail::circle_loop_edge finds one, by the distance from p to that circle's center; every other loop
// by q against point_in_polygon(loop_polygon(b, plane, l)). The first loop must be inside, every other
// loop outside. FaceId{} (invalid) when there is none.
inline cad::topo::FaceId find_access_face(const cad::topo::Body& b, cad::math::Vec3 access,
                                          cad::math::Point3 p, double tol) {
  namespace g = cad::geom;
  namespace m = cad::math;
  namespace t = cad::topo;
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    const t::FaceId f = t::make_handle<t::FaceTag>(i);
    const t::Face& fa = t::at(b, f);
    // Alive, not reversed, on a plane we can read.
    if (!fa.alive || fa.reversed)
      continue;
    const t::SurfaceRef surf = fa.surface;
    if (surf.kind != t::SurfaceKind::plane || !t::in_range(b, surf))
      continue;
    const g::Plane plane = b.planes[surf.index];
    // The plane faces exactly along the access direction.
    if (!detail::exactly(plane.normal.x, access.x) || !detail::exactly(plane.normal.y, access.y) ||
        !detail::exactly(plane.normal.z, access.z))
      continue;
    // The plane is the one at the extreme level.
    if (!(std::fabs(g::signed_distance(plane, p)) <= tol))
      continue;
    // The region test: inside the first loop, outside every other loop.
    const std::array<double, 2> qv = g::project(plane, p);
    const m::Point2 q{qv[0], qv[1]};
    bool outer = true;
    bool holds = true;
    for (t::LoopId l = fa.first_loop; l.valid(); l = t::at(b, l).next) {
      const t::EdgeId rim = detail::circle_loop_edge(b, l);
      bool want = false;
      if (rim.valid()) {
        const g::Circle& rc = b.circles[t::at(b, rim).curve.index];
        const double dist = m::length(p - rc.frame.origin);
        want = outer ? (dist < rc.radius) : (dist > rc.radius);
      } else {
        const m::Containment c = m::point_in_polygon(detail::loop_polygon(b, plane, l), q);
        want = outer ? c == m::Containment::inside : c == m::Containment::outside;
      }
      if (!want) {
        holds = false;
        break;
      }
      outer = false;
    }
    if (holds)
      return f;
  }
  return t::FaceId{};
}

// Which ring a recess op cuts. One choice, not a bool per shape: with three shapes a second bool
// would add a fourth combination that means nothing.
enum class RecessShape : std::uint8_t { rounded_rect, circle, slot };

// The ring of `shape`: rounded_rect cad::geom::rounded_rect_ring(c, size, radius); circle
// cad::geom::circle_ring(c, radius), size unused; slot cad::geom::slot_ring(c, size), radius unused.
// The error of the chosen constructor is returned unchanged. Cost: O(1). Pure.
inline cad::geom::RingResult shape_ring(RecessShape shape, cad::geom::Point2 c, cad::geom::Vec2 size,
                                        double radius) {
  switch (shape) {
  case RecessShape::rounded_rect:
    return cad::geom::rounded_rect_ring(c, size, radius);
  case RecessShape::circle:
    return cad::geom::circle_ring(c, radius);
  case RecessShape::slot:
    return cad::geom::slot_ring(c, size);
  }
  return {};
}

// The shared steps of the three ops; `shape` selects the profile (shape_ring) — rounded_rect for
// rounded_pocket, circle for round_hole, slot for slot_pocket.
inline RecessOpResult recess_op(const cad::topo::Body& body, cad::math::Vec3 access,
                                std::array<double, 2> center, std::array<double, 2> size,
                                double radius, RecessShape shape, double depth, double tol) {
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
  // Coordinate k of a point or a direction (0 x, 1 y, 2 z).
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
  auto dcoord = [](const m::Vec3& d, std::uint8_t k) -> double {
    switch (k) {
    case 0u:
      return d.x;
    case 1u:
      return d.y;
    default:
      return d.z;
    }
  };
  // 4. the ring in the part axes, so a bad profile is reported before any lookup.
  const g::Point2 r0{center[0], center[1]};
  const g::Vec2 s0{size[0], size[1]};
  g::RingResult rr = shape_ring(shape, r0, s0, radius);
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
  // 6. the point the profile is centred on, at the body's extreme along the access axis.
  const std::array<std::uint8_t, 2> ab = detail::profile_axes(axis);
  const double level = positive ? *coord(box.hi, axis) : *coord(box.lo, axis);
  m::Point3 p{0.0, 0.0, 0.0};
  *coord(p, axis) = level;
  *coord(p, ab[0]) = center[0];
  *coord(p, ab[1]) = center[1];
  // 7. the face cut into.
  const t::FaceId f = find_access_face(body, access, p, tol);
  if (!f.valid()) {
    res.error = RecessOpError::no_face;
    return res;
  }
  // 8. the face's x direction must run exactly along a profile axis.
  const g::Plane P = body.planes[t::at(body, f).surface.index];
  bool swap = false;
  if (detail::exactly(std::fabs(dcoord(P.x_dir, ab[0])), 1.0)) {
    swap = false;
  } else if (detail::exactly(std::fabs(dcoord(P.x_dir, ab[1])), 1.0)) {
    swap = true;
  } else {
    res.error = RecessOpError::skew_face;
    res.face = f;
    return res;
  }
  // 9. the ring in the face's frame.
  const std::array<double, 2> cv = g::project(P, p);
  const g::Point2 c{cv[0], cv[1]};
  rr = shape_ring(shape, c, swap ? g::Vec2{size[1], size[0]} : g::Vec2{size[0], size[1]}, radius);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    res.face = f;
    return res;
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
  return res;
}

// The through variant: recess_op's steps 1 and 3 to 9 exactly (no depth, so no bad_depth), then the
// exit, the check and the cut that D-065 gives. `shape` selects the profile as in recess_op; only
// RecessShape::circle is offered as an op now.
// Inputs: body, read only until the cut, which is on a copy; access, center, size, radius, shape and
// tol as in recess_op. Steps 10 to 13, with f the face found in step 7 and ring the ring built in f's
// frame in step 9:
//   10. ex = find_exit_face(body, f, ring, tol); an invalid face gives no_exit with face = f.
//   11. tc = check_through_recess(body, f, ring, ex.face, ex.depth, tol); anything but none gives
//       through_placement with through = tc, face = f, exit = ex.face and depth = ex.depth.
//   12. tb = add_through_recess(copy, f, ring, ex.face, ex.depth) on a copy of body; an error gives
//       through_build with through_build = tb.error and the same face, exit and depth.
//   13. success: the copy becomes res.body, with face = f, topo = tb.topo, exit = ex.face and
//       depth = ex.depth.
// Returns error == none on success; on failure body and topo stay empty, as recess_op leaves them.
// Cost: recess_op's plus find_exit_face's, check_through_recess's and add_through_recess's.
inline RecessOpResult recess_op_through(const cad::topo::Body& body, cad::math::Vec3 access,
                                        std::array<double, 2> center, std::array<double, 2> size,
                                        double radius, RecessShape shape, double tol) {
  namespace g = cad::geom;
  namespace m = cad::math;
  namespace t = cad::topo;
  RecessOpResult res;

  // 1. the tolerance.
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    res.error = RecessOpError::bad_tolerance;
    return res;
  }
  // 3. the access direction.
  std::uint8_t axis = 0;
  bool positive = false;
  if (!detail::access_axis(access, axis, positive)) {
    res.error = RecessOpError::bad_access;
    return res;
  }
  // Coordinate k of a point or a direction (0 x, 1 y, 2 z).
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
  auto dcoord = [](const m::Vec3& d, std::uint8_t k) -> double {
    switch (k) {
    case 0u:
      return d.x;
    case 1u:
      return d.y;
    default:
      return d.z;
    }
  };
  // 4. the ring in the part axes, so a bad profile is reported before any lookup.
  const g::Point2 r0{center[0], center[1]};
  const g::Vec2 s0{size[0], size[1]};
  g::RingResult rr = shape_ring(shape, r0, s0, radius);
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
  // 6. the point the profile is centred on, at the body's extreme along the access axis.
  const std::array<std::uint8_t, 2> ab = detail::profile_axes(axis);
  const double level = positive ? *coord(box.hi, axis) : *coord(box.lo, axis);
  m::Point3 p{0.0, 0.0, 0.0};
  *coord(p, axis) = level;
  *coord(p, ab[0]) = center[0];
  *coord(p, ab[1]) = center[1];
  // 7. the face cut into.
  const t::FaceId f = find_access_face(body, access, p, tol);
  if (!f.valid()) {
    res.error = RecessOpError::no_face;
    return res;
  }
  // 8. the face's x direction must run exactly along a profile axis.
  const g::Plane P = body.planes[t::at(body, f).surface.index];
  bool swap = false;
  if (detail::exactly(std::fabs(dcoord(P.x_dir, ab[0])), 1.0)) {
    swap = false;
  } else if (detail::exactly(std::fabs(dcoord(P.x_dir, ab[1])), 1.0)) {
    swap = true;
  } else {
    res.error = RecessOpError::skew_face;
    res.face = f;
    return res;
  }
  // 9. the ring in the face's frame.
  const std::array<double, 2> cv = g::project(P, p);
  const g::Point2 c{cv[0], cv[1]};
  rr = shape_ring(shape, c, swap ? g::Vec2{size[1], size[0]} : g::Vec2{size[0], size[1]}, radius);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    res.face = f;
    return res;
  }
  // 10. the face the hole comes out of.
  const ExitFace ex = find_exit_face(body, f, rr.ring, tol);
  if (!ex.face.valid()) {
    res.error = RecessOpError::no_exit;
    res.face = f;
    return res;
  }
  // 11. may it be cut through to that face?
  const ThroughCheck tc = check_through_recess(body, f, rr.ring, ex.face, ex.depth, tol);
  if (tc.error != ThroughCheckError::none) {
    res.error = RecessOpError::through_placement;
    res.through = tc;
    res.face = f;
    res.exit = ex.face;
    res.depth = ex.depth;
    return res;
  }
  // 12. the cut, on a copy so a failure leaves the input body alone.
  t::Body copy = body;
  const ThroughBuild tb = add_through_recess(copy, f, rr.ring, ex.face, ex.depth);
  if (tb.error != ThroughError::none) {
    res.error = RecessOpError::through_build;
    res.through_build = tb.error;
    res.face = f;
    res.exit = ex.face;
    res.depth = ex.depth;
    return res;
  }
  // 13. success.
  res.body = std::move(copy);
  res.face = f;
  res.topo = tb.topo;
  res.exit = ex.face;
  res.depth = ex.depth;
  return res;
}

}  // namespace detail

// A pocket with corners of radius `radius` (> 0): detail::recess_op with RecessShape::rounded_rect.
inline RecessOpResult rounded_pocket(const cad::topo::Body& body, cad::math::Vec3 access,
                                     std::array<double, 2> center, std::array<double, 2> size,
                                     double radius, double depth, double tol) {
  return detail::recess_op(body, access, center, size, radius, detail::RecessShape::rounded_rect,
                           depth, tol);
}

// A flat-bottomed round hole of radius `radius`: detail::recess_op with RecessShape::circle and
// size {0, 0}, which that shape ignores.
inline RecessOpResult round_hole(const cad::topo::Body& body, cad::math::Vec3 access,
                                 std::array<double, 2> center, double radius, double depth,
                                 double tol) {
  return detail::recess_op(body, access, center, std::array<double, 2>{0.0, 0.0}, radius,
                           detail::RecessShape::circle, depth, tol);
}

// A round hole of radius `radius` that goes right through the material: detail::recess_op_through with
// RecessShape::circle and size {0, 0}, which that shape ignores. It is located exactly as round_hole
// is (same access face, same frame, same profile axes), then cut from that face through to the exit
// face found by find_exit_face; res.exit and res.depth report the face it came out of and the distance
// to it. No depth is given — the exit face decides how far the hole goes.
// RecessOpError::no_exit, through_placement (through = its detail) and through_build
// (through_build = its detail) are the failures round_hole cannot give.
inline RecessOpResult round_hole_through(const cad::topo::Body& body, cad::math::Vec3 access,
                                         std::array<double, 2> center, double radius, double tol) {
  return detail::recess_op_through(body, access, center, std::array<double, 2>{0.0, 0.0}, radius,
                                   detail::RecessShape::circle, tol);
}

// A pocket whose outline is a slot: detail::recess_op with RecessShape::slot and radius 0.0, which
// that shape ignores. `center` and `size` are in the profile axes like rounded_pocket's (D-012):
// size[0] is the extent along the first profile axis and size[1] along the second; the longer is the
// slot's length, the shorter its width, and the ends are half circles of radius width / 2. The errors
// are recess_op's: a slot whose straight part has no length and a bad size give
// RecessOpError::ring with ring = too_round or bad_size.
inline RecessOpResult slot_pocket(const cad::topo::Body& body, cad::math::Vec3 access,
                                  std::array<double, 2> center, std::array<double, 2> size,
                                  double depth, double tol) {
  return detail::recess_op(body, access, center, size, 0.0, detail::RecessShape::slot, depth, tol);
}

}  // namespace cad::ops
