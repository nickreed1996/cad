// extrude_slot: the body of `op extrude` when the profile is a slot — a rectangle whose two
// short sides are half circles — extruded straight out of a coordinate plane. SPEC §4.2.4. The
// ring comes from cad/geom/slot_ring.hpp and the solid from make_ring_prism (T-249); plane,
// profile coordinates, offset and height mean the same as in extrude_polygon.
//
//   extrude_slot({50, 30}, {40, 12}, 2, 0.0, 5.0, 1e-6).roles
//   // end start side[-Y] round[+X] side[+Y] round[-X]
//
// (u, v) are the profile coordinates in mm. A profile point (u, v) is the part point
// {offset, u, v} on axis 0 (the YZ plane), {u, offset, v} on axis 1 (XZ) and
// {u, v, offset} on axis 2 (XY). On XZ they are swapped on the way in: with normal +Y a
// right-handed frame runs Z then X, so the ring's x is the profile's v (Z) and the ring's y is
// the profile's u (X). Swapping keeps u = X and v = Z for the caller.
//
// Face order and names: face 0 is "end", face 1 "start", then one face per ring edge in ring
// order. A flat side is "side[+Y]", named by the direction its outward normal faces; a round end
// is "round[+X]", named by the direction from its half circle's center to the middle of that half
// circle, which is the way that end of the slot bulges. The round ends are round[...] and not
// end[...] as on a slot pocket: an extrude already has a face called end, its far cap, so
// body.end and body.end[+X] would read as the same thing.
//
// Cost: O(1) — the ring has 4 edges. Builds and returns new values, so calls do not share work.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/slot_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/ops/roles.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"
#include "cad/topo/handle.hpp"

namespace cad::ops {

// The outcome of extrude_slot. On success error == none, body is the solid and roles has one
// entry per face; otherwise body and roles are empty. ring and prism carry the lower call's
// reason when error names it, none otherwise.
struct ExtrudeSlotResult {
  ExtrudeError error = ExtrudeError::none;
  cad::geom::RingError ring = cad::geom::RingError::none;
  RingPrismError prism = RingPrismError::none;
  cad::topo::Body body;
  std::vector<std::string> roles;
};

// Extrudes a slot profile straight out of a coordinate plane, giving every face its role.
// Inputs: `center` and `size` in profile coordinates (u, v) in mm; `size` is the slot's overall
// extent in u and in v, the longer of the two is the length and a square is refused by the ring.
// `axis` is the plane's normal (0: YZ, 1: XZ, 2: XY), `offset` the plane's position along that
// axis in mm, `height` the length of the extrusion along +axis in mm, `tol` the tolerance in mm
// handed to the prism builder.
// Returns an ExtrudeSlotResult. The checks run in this order and the first failure ends the call
// with an empty body and empty roles: a tol that is not finite and > 0 is bad_tolerance, an axis
// over 2 bad_axis, an offset that is not finite bad_offset, a height that is not finite and > 0
// bad_height, a refused ring ring (with its reason in `ring`), a failed prism prism (in `prism`).
inline ExtrudeSlotResult extrude_slot(std::array<double, 2> center, std::array<double, 2> size,
                                      std::uint8_t axis, double offset, double height,
                                      double tol) {
  ExtrudeSlotResult out;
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

  // The base plane and the ring, one fixed frame per axis. Axis 1 swaps u and v; see above.
  cad::geom::Plane base;
  cad::geom::RingResult rr;
  if (axis == 0) {
    base = cad::geom::Plane{{offset, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
    rr = cad::geom::slot_ring(cad::math::Point2{center[0], center[1]},
                              cad::math::Vec2{size[0], size[1]});
  } else if (axis == 1) {
    base = cad::geom::Plane{{0.0, offset, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
    rr = cad::geom::slot_ring(cad::math::Point2{center[1], center[0]},
                              cad::math::Vec2{size[1], size[0]});
  } else {
    base = cad::geom::Plane{{0.0, 0.0, offset}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    rr = cad::geom::slot_ring(cad::math::Point2{center[0], center[1]},
                              cad::math::Vec2{size[0], size[1]});
  }
  if (rr.error != cad::geom::RingError::none) {
    out.error = ExtrudeError::ring;
    out.ring = rr.error;
    return out;
  }

  RingPrismBuild pb = make_ring_prism(rr.ring, base, height, tol);
  if (pb.error != RingPrismError::none) {
    out.error = ExtrudeError::prism;
    out.prism = pb.error;
    return out;
  }

  // The roles, read from the prism before its body is moved out. Side k of the prism is face
  // k + kExtrudeFirstSide, with ring edge k of the start face under it.
  const cad::topo::Body& b = pb.body;
  out.roles.reserve(b.faces.size());
  out.roles.push_back("end");
  out.roles.push_back("start");
  const std::uint32_t n = static_cast<std::uint32_t>(b.faces.size());
  for (std::uint32_t f = kExtrudeFirstSide; f < n; ++f) {
    if (b.faces[f].surface.kind == cad::topo::SurfaceKind::plane) {
      out.roles.push_back("side[" +
                          side_of(outward_normal(b, cad::topo::make_handle<cad::topo::FaceTag>(f))) +
                          "]");
    } else {
      const cad::topo::Edge& e = b.edges[f - kExtrudeFirstSide];
      const cad::math::Point3 mid = cad::topo::curve_point(b, e.curve, 0.5 * (e.t0 + e.t1));
      const cad::math::Point3 c = b.circles[e.curve.index].frame.origin;
      out.roles.push_back("round[" +
                          side_of(cad::math::Vec3{mid.x - c.x, mid.y - c.y, mid.z - c.z}) + "]");
    }
  }
  out.body = std::move(pb.body);
  return out;
}

}  // namespace cad::ops
