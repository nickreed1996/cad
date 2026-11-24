// extrude.hpp — extrude_polygon: the solid of `op extrude` for a straight-sided profile (D-015,
// SPEC §4.1). The profile is a list of 2D points lying in one of the three coordinate planes; the
// solid is the prism over it, from the plane's offset toward that plane's positive normal. The work
// is two calls: polygon_ring, which refuses point lists that are not a polygon, and make_prism, which
// builds the body. Reading the statement, naming the faces and profiles with arcs are later tasks.
//
// The planes and the coordinate rule (D-012). axis is the plane's normal: 0 = plane YZ (normal +X),
// 1 = plane XZ (normal +Y), 2 = plane XY (normal +Z). A profile point (u, v) is the part point with
// coordinate axis = level and the other two coordinates u and v in x, y, z order:
//   axis 0: {level, u, v};   axis 1: {u, level, v};   axis 2: {u, v, level}.
//
// Which face is which. Face 0 is the end (at offset + height, facing +axis), face 1 the start (in the
// profile plane, facing -axis), face kExtrudeFirstSide + k the side over base edge k. That is
// make_prism's face order — its top, its bottom, then its sides — with the height pointing from the
// profile plane toward the end, so the start is the bottom and the end the top.
//
// Why the base is sometimes walked backwards. make_prism wants its base anticlockwise seen from the
// side the height points to. The view direction decides whether the file's (u, v) turn anticlockwise
// or clockwise: seen from +Z the pair (x, y) turns anticlockwise, and seen from +X so does (y, z),
// because the profile coordinates are the next two coordinates of a right-handed frame; seen from +Y
// the pair (x, z) turns clockwise, since x cross z = -y. So on plane XZ an anticlockwise list must be
// reversed to satisfy make_prism, and on the other two planes a clockwise list must be.
//
// Why the first point stays first. The reversed base is idx = 0, n-1, n-2, .. 1, not n-1, .. 1, 0: the
// body's vertex 0 is the file's first point whichever way round the list runs, so the entity order
// depends on the winding no more than it must.
//
// What side_edge is for. The faces are named by index, so a caller that wants "the wall the file's
// edge 2 made" needs the map: side_edge[k] is the file's edge under face kExtrudeFirstSide + k. The
// sides follow the base, which may run backwards, so the mapping is not the identity.
//
// Cost: polygon_ring's O(n^2) crossing test plus make_prism's checks and Euler-operator sequence.
// Pure: no state, no allocation shared between calls, safe to call from several threads at once.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why extrude_polygon refused its input. The checks run in the order of the enumerators, so an input
// that breaks several rules always reports the same single reason. ring and prism mean a lower call
// refused: see ExtrudeResult::ring and ExtrudeResult::prism for which rule.
enum class ExtrudeError : std::uint8_t {
  none,           // success
  bad_tolerance,  // tol is not finite and > 0
  bad_axis,       // axis is not 0, 1 or 2
  bad_offset,     // offset is not finite
  bad_height,     // height is not finite and > 0
  ring,           // polygon_ring refused the points: see ExtrudeResult::ring
  prism,          // make_prism refused the solid: see ExtrudeResult::prism
  onto_body,      // set by the op runner: the part already has a body (a union is a later task)
};

// The faces of an extruded body, by index: the end (at offset + height, facing +axis), the start (in
// the profile plane, facing -axis), then one side per edge.
inline constexpr std::uint32_t kExtrudeEnd = 0;
inline constexpr std::uint32_t kExtrudeStart = 1;
inline constexpr std::uint32_t kExtrudeFirstSide = 2;

// The result of extrude_polygon: on success error == none, body is the solid and side_edge has one
// entry per profile edge; otherwise error names the first rule that applied and body and side_edge are
// empty. ring and prism carry the reason the lower call gave when error names it, and stay
// RingError::none and PrismError::none otherwise.
struct ExtrudeResult {
  ExtrudeError error = ExtrudeError::none;
  cad::geom::RingError ring = cad::geom::RingError::none;
  PrismError prism = PrismError::none;
  cad::topo::Body body;
  std::vector<std::uint32_t> side_edge;  // side_edge[k]: the file's edge under face kExtrudeFirstSide + k
};

// The solid extruded from points, tol the body's linear tolerance (every comparison it makes).
// points[i] is a profile point (u, v), the part point being {level, u, v}, {u, level, v} or
// {u, v, level} for axis 0, 1 or 2, with level = offset; the extrusion runs from that plane to
// offset + height along the plane's positive normal. Checks, in order, each ending the call with an
// empty body and an empty side_edge:
//   1 bad_tolerance: tol is not finite and > 0.0.
//   2 bad_axis: axis > 2.
//   3 bad_offset: offset is not finite.
//   4 bad_height: height is not finite and > 0.0.
//   5 ring: polygon_ring refused the same points, for its own reason (fewer than 3 of them, a
//     coordinate that is not finite, a corner that does not turn, two edges that cross).
//   6 prism: make_prism refused the base and height, for the reason in prism.
// On success body is the prism and side_edge[k] names, for face kExtrudeFirstSide + k, the file's
// edge e = points[e] -> points[(e + 1) % n] that the side was built over. The winding of the result is
// fixed by axis and the points' turning direction, never asked of the caller; the steps say which.
// Cost: polygon_ring's O(n^2) plus make_prism. Not noexcept: the body and side_edge allocate.
inline ExtrudeResult extrude_polygon(std::span<const std::array<double, 2>> points, std::uint8_t axis,
                                     double offset, double height, double tol) {
  const std::size_t n = points.size();
  const auto fail = [](ExtrudeError e) {
    return ExtrudeResult{e, cad::geom::RingError::none, PrismError::none, cad::topo::Body{},
                         std::vector<std::uint32_t>{}};
  };

  // 1..4. The input checks, before anything indexes points or compares against tol.
  if (!(std::isfinite(tol) && tol > 0.0))
    return fail(ExtrudeError::bad_tolerance);
  if (axis > 2)
    return fail(ExtrudeError::bad_axis);
  if (!std::isfinite(offset))
    return fail(ExtrudeError::bad_offset);
  if (!(std::isfinite(height) && height > 0.0))
    return fail(ExtrudeError::bad_height);

  // 5. The profile check. Only the verdict is used; the ring polygon_ring builds is not needed here.
  std::vector<cad::math::Point2> q(n);
  for (std::size_t i = 0; i < n; ++i)
    q[i] = cad::math::Point2{points[i][0], points[i][1]};
  const cad::geom::RingResult rr = cad::geom::polygon_ring(q);
  if (rr.error != cad::geom::RingError::none) {
    ExtrudeResult out = fail(ExtrudeError::ring);
    out.ring = rr.error;
    return out;
  }

  // 6. The turning direction: twice the signed area of the profile, summed in polygon_ring's order.
  double a2 = 0.0;
  for (std::size_t i = 1; i + 1 < n; ++i)
    a2 = a2 + cad::geom::detail::orient2(q[0], q[i], q[i + 1]);
  const bool ccw = a2 > 0.0;
  const bool forward = (axis == 1) ? !ccw : ccw;

  // 7. The base: the file's points at level = offset, first point first, backwards when forward is
  // false.
  std::vector<std::uint32_t> idx(n);
  for (std::size_t k = 0; k < n; ++k)
    idx[k] = static_cast<std::uint32_t>(forward ? k : (k == 0 ? 0 : n - k));
  std::vector<cad::math::Point3> base(n);
  for (std::size_t k = 0; k < n; ++k) {
    const double u = points[idx[k]][0];
    const double v = points[idx[k]][1];
    base[k] = axis == 0 ? cad::math::Point3{offset, u, v}
            : axis == 1 ? cad::math::Point3{u, offset, v}
                        : cad::math::Point3{u, v, offset};
  }

  // 8. The height: `height` on the plane's normal coordinate, nothing on the other two.
  cad::math::Vec3 h{0.0, 0.0, 0.0};
  if (axis == 0)
    h.x = height;
  else if (axis == 1)
    h.y = height;
  else
    h.z = height;
  PrismBuild pb = make_prism(base, h, tol);
  if (pb.error != PrismError::none) {
    ExtrudeResult out = fail(ExtrudeError::prism);
    out.prism = pb.error;
    return out;
  }

  // 9. The prism's top face is the end, its bottom the start, its side k the side over base edge k,
  // which is the file's edge idx[k] -> idx[k] - 1 when the base runs backwards.
  ExtrudeResult out;
  out.body = std::move(pb.body);
  out.side_edge.resize(n);
  for (std::size_t k = 0; k < n; ++k)
    out.side_edge[k] = forward ? idx[k] : idx[(k + 1) % n];
  return out;
}

}  // namespace cad::ops
