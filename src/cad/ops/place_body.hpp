// place_body.hpp — a copy of a body with all of its geometry moved by a rigid transform: one
// instance of a part placed in an assembly's coordinates (SPEC.md §6, D-046).
//
// The rules. The result is a copy of `body` in which
//   1. every vertex's point is apply(tr, point) — every vertex, alive or not;
//   2. every frame — each element of planes, and the `frame` of each element of cylinders, cones,
//      spheres, tori, circles and ellipses — has origin = apply(tr, origin), a point that is turned
//      and shifted, and x_dir, y_dir and normal = apply(tr, that vector), a direction that is turned
//      and not shifted;
//   3. every line has origin = apply(tr, origin) and dir = apply(tr, dir);
//   4. nothing else changes: radii, half angles, tolerances, alive flags, every topology record, and
//      every edge's t0 and t1 are copied as they are.
// Each value is computed by exactly one apply call on the original value, so the result is the same on
// every build (D-004).
//
// Precondition (not checked): tr is a rigid motion — a rotation followed by a translation, what
// instance_transform gives. With any other tr the copy is returned as computed and is in general not a
// valid body.
//
// Why geometry moves and topology does not. A rigid motion keeps every incidence, so the copy's faces,
// loops and edges are the original's records. Edge parameters stay because a curve's parameter is
// measured in its own frame — a circle's angle from its x_dir, a line's distance from its origin along
// dir — and the frame moves with the body. Radii and tolerances stay because a rigid motion keeps
// lengths. Dead vertices and unreferenced geometry are moved too: skipping them would need the flags to
// be trusted, and a body restored from them later would be half moved. A copy rather than in place,
// because the same part is usually placed several times.
//
// Cost: one copy of the body plus O(vertices + surfaces + curves). Thread safety: reads its arguments
// and allocates only what it returns.
//
// Builds on "cad/geom/plane.hpp", "cad/math/transform.hpp" and "cad/topo/body.hpp" and adds no
// dependencies of its own.
#pragma once

#include "cad/geom/plane.hpp"
#include "cad/math/transform.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

namespace detail {

// The transform applied to a frame: its origin as a point, its three directions as vectors, so the
// origin is turned and shifted and the directions are turned only. Each of the four values is one
// apply call on the corresponding input (D-004).
inline cad::geom::Plane placed_frame(const cad::geom::Plane& f,
                                     const cad::math::Transform& tr) noexcept {
  return cad::geom::Plane{cad::math::apply(tr, f.origin), cad::math::apply(tr, f.x_dir),
                          cad::math::apply(tr, f.y_dir), cad::math::apply(tr, f.normal)};
}

}  // namespace detail

// A copy of `body` in which every vertex point, surface frame and curve is moved by `tr`, and nothing
// else is changed — see the four rules at the top of this file. `tr` is in the units `body` is in and
// must be a rigid motion (a rotation followed by a translation, what instance_transform gives); it is
// not checked, and with any other transform the copy is returned as computed and is in general not a
// valid body. `body` itself is not modified. Cost: one copy of the body plus O(vertices + surfaces +
// curves). Thread safety: reads its arguments and allocates only what it returns.
inline cad::topo::Body placed_body(const cad::topo::Body& body,
                                   const cad::math::Transform& tr) {
  cad::topo::Body out = body;
  for (auto& v : out.vertices) v.point = cad::math::apply(tr, v.point);
  for (auto& f : out.planes) f = detail::placed_frame(f, tr);
  for (auto& c : out.cylinders) c.frame = detail::placed_frame(c.frame, tr);
  for (auto& c : out.cones) c.frame = detail::placed_frame(c.frame, tr);
  for (auto& s : out.spheres) s.frame = detail::placed_frame(s.frame, tr);
  for (auto& s : out.tori) s.frame = detail::placed_frame(s.frame, tr);
  for (auto& c : out.circles) c.frame = detail::placed_frame(c.frame, tr);
  for (auto& e : out.ellipses) e.frame = detail::placed_frame(e.frame, tr);
  for (auto& l : out.lines) {
    l.origin = cad::math::apply(tr, l.origin);
    l.dir = cad::math::apply(tr, l.dir);
  }
  return out;
}

}  // namespace cad::ops
