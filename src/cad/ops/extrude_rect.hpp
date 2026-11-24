// extrude_rect.hpp — the body of `op extrude` with a rect profile and corner_radius (D-015): a
// rectangle with rounded corners on a coordinate plane, extruded along that plane's positive normal.
//
//   extrude_rounded_rect({50, 30}, {100, 60}, 5.0, 2, 0.0, 20.0, 1e-6)
//   // the box x 0..100, y 0..60, z 0..20 with four corners of radius 5: 10 faces
//
// `center` and `size` are profile coordinates (u, v) in mm and a profile point (u, v) is the part
// point {offset, u, v} for axis 0, {u, offset, v} for axis 1 and {u, v, offset} for axis 2 — exactly
// as for extrude_polygon. `axis` is the plane's normal (0: the YZ plane, 1: XZ, 2: XY), `offset` the
// plane's position along that axis and `height` the length of the extrusion along +axis.
//
// Why the XZ case swaps u and v. make_ring_prism needs a right-handed frame whose normal is the +axis
// direction (D-004), and with normal +Y that frame runs Z then X: the ring's x is the profile's v (Z)
// and the ring's y is the profile's u (X). Swapping the two keeps u = X and v = Z for the caller.
//
// Which face is which: face 0 the end at offset + height, face 1 the start in the profile plane,
// faces 2 .. 9 the sides and corners in the ring's order — the names come from extrude_ring_roles,
// not from an order promised here.
//
// Cost: O(1) — 8 ring edges. Thread safety: builds and returns a new Body; reads its arguments only.
//
// Only <array>, <cmath>, <cstdint>, <utility>, "cad/geom/plane.hpp", "cad/geom/ring2.hpp",
// "cad/math/point2.hpp", "cad/math/point3.hpp", "cad/math/vec2.hpp", "cad/math/vec3.hpp",
// "cad/ops/extrude.hpp", "cad/ops/ring_prism.hpp" and "cad/topo/body.hpp".
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// The result of extrude_rounded_rect: on success error == none and body is the solid; otherwise body
// is empty. ring and prism carry the lower call's reason when error names it (ExtrudeError::ring,
// ExtrudeError::prism) and stay none otherwise.
struct ExtrudeRectResult {
  ExtrudeError error = ExtrudeError::none;
  cad::geom::RingError ring = cad::geom::RingError::none;
  RingPrismError prism = RingPrismError::none;
  cad::topo::Body body;
};

// The rounded rectangle extruded off a coordinate plane: the ring of rounded_rect_ring with centre
// `center` and size `size` (both profile coordinates (u, v) in mm) and corner `radius` mm, on the
// plane whose normal is the +axis direction (0: YZ, 1: XZ, 2: XY) at `offset` mm along that axis,
// extruded `height` mm along +axis. A profile point (u, v) is the part point {offset, u, v} for axis
// 0, {u, offset, v} for axis 1 and {u, v, offset} for axis 2; on the XZ plane the ring's u and v are
// swapped internally so the caller's u stays X and its v stays Z. `tol` is the working tolerance in
// mm, passed to the prism.
//
// The checks run in this order and the first failure ends the call with an empty body: tol not finite
// or not > 0 → bad_tolerance; axis > 2 → bad_axis; offset not finite → bad_offset; height not finite
// or not > 0 → bad_height; the ring cannot be built → error = ring with `ring` the ring's reason; the
// prism fails → error = prism with `prism` its reason — a height that is positive but no more than
// tol arrives here as bad_height. Otherwise error == none and body is the solid.
//
// Thread safety: reads its arguments only and returns a new Body, so concurrent calls are safe.
inline ExtrudeRectResult extrude_rounded_rect(std::array<double, 2> center,
                                              std::array<double, 2> size, double radius,
                                              std::uint8_t axis, double offset, double height,
                                              double tol) {
  ExtrudeRectResult result;
  if (!(std::isfinite(tol) && tol > 0.0)) {
    result.error = ExtrudeError::bad_tolerance;
    return result;
  }
  if (axis > 2) {
    result.error = ExtrudeError::bad_axis;
    return result;
  }
  if (!std::isfinite(offset)) {
    result.error = ExtrudeError::bad_offset;
    return result;
  }
  if (!(std::isfinite(height) && height > 0.0)) {
    result.error = ExtrudeError::bad_height;
    return result;
  }

  cad::geom::Plane base;
  cad::geom::RingResult ring;
  if (axis == 0) {
    base = cad::geom::Plane{{offset, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
    ring = cad::geom::rounded_rect_ring({center[0], center[1]}, {size[0], size[1]}, radius);
  } else if (axis == 1) {
    base = cad::geom::Plane{{0.0, offset, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
    ring = cad::geom::rounded_rect_ring({center[1], center[0]}, {size[1], size[0]}, radius);
  } else {
    base = cad::geom::Plane{{0.0, 0.0, offset}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    ring = cad::geom::rounded_rect_ring({center[0], center[1]}, {size[0], size[1]}, radius);
  }
  if (ring.error != cad::geom::RingError::none) {
    result.error = ExtrudeError::ring;
    result.ring = ring.error;
    return result;
  }

  RingPrismBuild prism_build = make_ring_prism(ring.ring, base, height, tol);
  if (prism_build.error != RingPrismError::none) {
    result.error = ExtrudeError::prism;
    result.prism = prism_build.error;
    return result;
  }
  result.body = std::move(prism_build.body);
  return result;
}

}  // namespace cad::ops
