// Is a face of a body clear of everything that goes along an axis?
//
// Why this exists. A hole drilled along the axis of a turned part — a centre hole in the end of a
// shaft — is refused today because `check_recess` compares the hole's box with the box of every
// other face, and the box of a coaxial wall or shoulder is the whole cross-section of the part. The
// test here says such a face is in fact clear: everything within `reach` of the axis stays strictly
// inside a coaxial cylinder or cone wall, and passes through the middle of a shoulder.
//
// Meaning of the terms. A point is within `reach` of the axis when its distance from that line is
// less than `reach`; `reach` is a length in the body's length unit. "On the axis" is frame_on_axis:
// the frame's own axis and the given line agree within tol, measured as the distances of two points
// of the frame's axis from that line — a test in lengths, with no angle tolerance of its own.
//
// The three face kinds it answers for, and why each rule is right:
// - Cylinder wall: every point of the face is at the cylinder's radius from its axis, so what stays
//   within reach of that axis never meets the face when the radius is larger than reach.
// - Cone wall: every point of a frustum wall is at the cone's narrow radius or more from the axis
//   (D-022), so the same holds with that radius.
// - Plane: a shoulder is a ring between two circles on the axis, and what is within reach of the
//   axis passes through the middle when both radii are larger. A disc — one loop — is the end of
//   the part: what goes along the axis goes THROUGH it, so it is never clear. A plane face is judged
//   by its circles alone, whichever way it faces.
// A reversed cylinder or cone is the wall of a hole: the space inside it is empty, and what goes
// there is for another test to judge, so neither is called clear here.
//
// The test is conservative: false never claims a collision, only that this test cannot rule one out.
//
// Cost: O(loops of the face). Thread safety: reads b only, so concurrent const access is safe.
// There is no hidden tolerance — tol is the caller's, in the body's length unit.
//
// Only <cstdint> and the geometry, math and topology headers named below.
#pragma once

#include <cstdint>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// True when `frame`'s own axis is the line through c along n, to within tol.
//
// What it computes: d0 = length(cross(frame.origin - c, n)) and d1 = length(cross((frame.origin +
// frame.normal) - c, n)), the distances from the line of the frame's origin and of the point one
// length unit along its normal. The result is !(d0 > tol) && !(d1 > tol): both within tol means the
// two lines agree within tol over that unit.
//
// Inputs: c is a point of the line, n a unit vector giving its direction, tol a length in the body's
// unit. n's sign does not matter — the length of a cross product is the same for n and -n.
inline bool frame_on_axis(const cad::geom::Plane& frame, cad::math::Point3 c,
                          cad::math::Vec3 n, double tol) noexcept {
  const cad::math::Vec3 p0 = frame.origin - c;
  const cad::math::Vec3 p1 = (frame.origin + frame.normal) - c;
  const double d0 = cad::math::length(cad::math::cross(p0, n));
  const double d1 = cad::math::length(cad::math::cross(p1, n));
  return !(d0 > tol) && !(d1 > tol);
}

// True when face f of b is clear of every point within `reach` of the line through c along n.
//
// Inputs: b the body, read only; f the face; c a point of the line and n a unit vector along it;
// `reach` the radius of the cylinder of space to keep free and tol the agreement allowed on the
// axis, both lengths in the body's unit. All radius comparisons are strict: a radius equal to reach
// is not clear.
//
// Cases, in order: false when f is not in range, the face is not alive, or its surface ref is not in
// range. A cylinder is clear exactly when the face is not reversed, its cylinder is on the axis and
// its radius > reach; a cone the same with its narrow radius. Any surface other than a plane, a
// cylinder or a cone gives false. A plane (reversed or not) is judged by the circles of its loops:
// false unless every loop is one coedge on a closed edge whose curve is a circle in range, on the
// axis and with radius > reach, and then true exactly when the face had at least 2 loops.
inline bool clears_axis(const cad::topo::Body& b, cad::topo::FaceId f, cad::math::Point3 c,
                        cad::math::Vec3 n, double reach, double tol) {
  using cad::topo::SurfaceKind;
  if (!in_range(b, f) || !at(b, f).alive) return false;
  const cad::topo::Face& face = at(b, f);
  if (!in_range(b, face.surface)) return false;
  switch (face.surface.kind) {
    case SurfaceKind::cylinder: {
      const cad::geom::Cylinder& cy = b.cylinders[face.surface.index];
      return !face.reversed && frame_on_axis(cy.frame, c, n, tol) && cy.radius > reach;
    }
    case SurfaceKind::cone: {
      const cad::geom::Cone& co = b.cones[face.surface.index];
      return !face.reversed && frame_on_axis(co.frame, c, n, tol) && co.radius > reach;
    }
    case SurfaceKind::plane:
      break;
    default:
      return false;
  }
  std::uint32_t count = 0;
  for (cad::topo::LoopId l = face.first_loop; in_range(b, l); l = at(b, l).next) {
    ++count;
    const cad::topo::CoedgeId first = at(b, l).first;
    if (!in_range(b, first)) return false;
    const cad::topo::CoedgeId next = at(b, first).next;
    if (!in_range(b, next) || !(next == first)) return false;
    const cad::topo::EdgeId e = at(b, first).edge;
    if (!in_range(b, e)) return false;
    const cad::topo::Edge& edge = at(b, e);
    if (!(edge.v0 == edge.v1)) return false;
    if (edge.curve.kind != cad::topo::CurveKind::circle || !in_range(b, edge.curve)) return false;
    const cad::geom::Circle& ci = b.circles[edge.curve.index];
    if (!frame_on_axis(ci.frame, c, n, tol) || !(ci.radius > reach)) return false;
  }
  return count >= 2u;
}

}  // namespace cad::ops
