// slot_ring.hpp — the closed 2D profile of a slot: a rectangle whose two short sides are replaced
// by half circles, the shape one pass of an end mill leaves. SPEC §4.2.4 allows the simple profiles
// rect, circle, slot and polygon inline; this is the third of them — 4 edges, 2 lines and 2
// half-circle arcs — built next to the constructors of ring2.hpp. It is its own constructor rather
// than a call of rounded_rect_ring because a slot is exactly the shape rounded_rect_ring refuses
// with too_round: its short sides have no straight length left. Reading the statement and cutting
// the pocket are later tasks.
//
// Fixed edge order, anticlockwise. With hx = size.x / 2.0, hy = size.y / 2.0, x0 = c.x - hx,
// x1 = c.x + hx, y0 = c.y - hy, y1 = c.y + hy. Long in x (size.x > size.y), r = hy, xi0 = x0 + r,
// xi1 = x1 - r:
//   0 line, side -Y, start (xi0, y0)
//   1 arc,  end +X, start (xi1, y0), center (xi1, c.y), radius r, t0 = 3 quarter turns, t1 = 5
//   2 line, side +Y, start (xi1, y1)
//   3 arc,  end -X, start (xi0, y1), center (xi0, c.y), radius r, t0 = 1 quarter turn,  t1 = 3
// Long in y, or square, r = hx, yi0 = y0 + r, yi1 = y1 - r:
//   0 line, side +X, start (x1, yi0)
//   1 arc,  end +Y, start (x1, yi1), center (c.x, yi1), radius r, t0 = 0, t1 = 2 quarter turns
//   2 line, side -X, start (x0, yi1)
//   3 arc,  end -Y, start (x0, yi0), center (c.x, yi0), radius r, t0 = 2 quarter turns, t1 = 4
// A line edge leaves center {} and radius, t0 and t1 at 0, as rounded_rect_ring's lines do.
//
// The +X end runs from 3 to 5 quarter turns rather than -1 to 1 because a ring's arcs keep
// 0 <= t0 < 2 pi and t0 < t1 <= t0 + 2 pi (ring2.hpp), and ring_box tests the axis angles
// k = 0 .. 7 against [t0, t1] exactly; shifted up, the angle 2 pi (k = 4) lies in the range and
// that end's outermost point is found. There is no radius argument: the ends of a slot are half
// circles by definition, so the width fixes the radius and a second number could only disagree
// with it. The longer side decides the direction instead of an argument of its own so a slot is
// written one way and its file stays canonical; a slot wider than long is the same slot turned.
//
// ring_area and ring_box of ring2.hpp work on the result unchanged.
// Cost: O(1). Pure, holds no state and is safe to call from several threads at once.
#pragma once

#include <cmath>

#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/vec2.hpp"

namespace cad::geom {

using cad::math::Point2;
using cad::math::Vec2;

// A slot centered at c whose overall extent is size.x by size.y: the longer of the two is its
// length, the shorter its width, and the ends are half circles of radius width / 2. Checks, in
// order, each ending the call (on failure the returned ring has no edges): bad_center unless c.x
// and c.y are finite; bad_size unless size.x and size.y are both finite and > 0; bad_size unless
// the four outer coordinates are all finite; too_round unless the straight part of the length has
// a positive length. Cost: O(1). Pure.
inline RingResult slot_ring(Point2 c, Vec2 size) {
  RingResult out;
  if (!std::isfinite(c.x) || !std::isfinite(c.y)) {
    out.error = RingError::bad_center;
    return out;
  }
  if (!(std::isfinite(size.x) && size.x > 0.0) || !(std::isfinite(size.y) && size.y > 0.0)) {
    out.error = RingError::bad_size;
    return out;
  }
  const double hx = size.x / 2.0;
  const double hy = size.y / 2.0;
  const double x0 = c.x - hx;
  const double x1 = c.x + hx;
  const double y0 = c.y - hy;
  const double y1 = c.y + hy;
  if (!std::isfinite(x0) || !std::isfinite(x1) || !std::isfinite(y0) || !std::isfinite(y1)) {
    out.error = RingError::bad_size;
    return out;
  }
  const auto arc = [&](int k0, int k1, double r) {
    return RingEdge{true,
                    {},
                    {},
                    r,
                    static_cast<double>(k0) * kQuarterTurn,
                    static_cast<double>(k1) * kQuarterTurn};
  };
  Ring ring;
  if (size.x > size.y) {
    const double r = hy;
    const double xi0 = x0 + r;
    const double xi1 = x1 - r;
    if (!(xi0 < xi1)) {
      out.error = RingError::too_round;
      return out;
    }
    ring.edges.push_back(RingEdge{false, {xi0, y0}, {}, 0.0, 0.0, 0.0});
    {
      RingEdge e = arc(3, 5, r);
      e.start = {xi1, y0};
      e.center = {xi1, c.y};
      ring.edges.push_back(e);
    }
    ring.edges.push_back(RingEdge{false, {xi1, y1}, {}, 0.0, 0.0, 0.0});
    {
      RingEdge e = arc(1, 3, r);
      e.start = {xi0, y1};
      e.center = {xi0, c.y};
      ring.edges.push_back(e);
    }
  } else {
    const double r = hx;
    const double yi0 = y0 + r;
    const double yi1 = y1 - r;
    if (!(yi0 < yi1)) {
      out.error = RingError::too_round;
      return out;
    }
    ring.edges.push_back(RingEdge{false, {x1, yi0}, {}, 0.0, 0.0, 0.0});
    {
      RingEdge e = arc(0, 2, r);
      e.start = {x1, yi1};
      e.center = {c.x, yi1};
      ring.edges.push_back(e);
    }
    ring.edges.push_back(RingEdge{false, {x0, yi1}, {}, 0.0, 0.0, 0.0});
    {
      RingEdge e = arc(2, 4, r);
      e.start = {x0, yi0};
      e.center = {c.x, yi0};
      ring.edges.push_back(e);
    }
  }
  out.ring = ring;
  return out;
}

}  // namespace cad::geom
