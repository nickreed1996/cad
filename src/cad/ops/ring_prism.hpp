// The solid over a cad::geom::Ring: make_ring_prism builds the prism whose profile is a ring whose
// edges are lines and arcs running either way — two plane ends, a plane side over every line edge
// and a cylinder side over every arc edge.
//
// This is the body the extrude op will make for a `corner_radius` profile and for round profiles
// (D-015); wiring it into the op is a later task. For straight-sided profiles make_prism is the one
// to use; this function needs no more than the ring's own data.
//
// Example (counts from the test):
//
//     ring = rounded_rect_ring({50, 30}, {100, 60}, 5)   // 8 edges: line, arc, line, arc, ...
//     make_ring_prism(ring, Plane{}, 20.0, 1e-6)         // 16 vertices, 24 edges, 10 faces
//
// Which entity is which, for a ring of m edges (the topology comes from prism_topology):
//   vertex k          at the ring edge k's start point, in the base plane
//   vertex m + k      that point raised by height along the base normal
//   face 0            the top end, face 1 the bottom end, face 2 + k the side over ring edge k
//   edge k            the bottom edge over ring edge k, from vertex k to vertex (k + 1) % m
//   edge m + k        the vertical from vertex k to vertex m + k
//   edge 2m + k       the top edge over ring edge k, from vertex m + k to vertex m + (k + 1) % m
// A side is a Plane over a line edge and a Cylinder over an arc edge; the bottom and top edge over
// an arc ring edge carries a Circle, every other edge a Line.
//
// For an anticlockwise arc no face is reversed and no circle frame is flipped, because
// prism_topology runs every bottom and top edge WITH the ring — its v0 is the ring edge's start
// point — and such an arc is anticlockwise in the ring's own coordinates, which is the base plane's
// positive side. So the circle frames and the cylinder's axis already point the way the faces need
// them to.
//
// A clockwise arc is the one exception: t1 < t0, so the ring runs from t0 DOWN to t1 about its
// center. That is the shape filleted_polygon_ring gives a rounded inside corner (D-020). Its side
// is the same Cylinder with the face marked reversed: a cylinder's normal points away from its axis,
// and over an inside corner the material is on that side, so the face's outward direction is toward
// the axis. Its bottom edge k and top edge 2m + k carry a Circle whose frame is flipped — x_dir
// kept, y_dir and normal negated — over the angle range -t0 to -t1. In the flipped frame the point
// at angle s is the base frame's point at angle -s, so the ring's run from t0 down to t1 becomes a
// run from -t0 up to -t1: the curve at -t0 is still the arc's start point, and the edge's parameter
// increases along the edge.
//
// The caller must guarantee what is not checked here: that `ring` is closed (edge k ends where
// edge k + 1 starts), simple and anticlockwise. Rings come from a ring constructor, which
// guarantees it. A ring that breaks it builds a body that is not a valid solid.
//
// Cost: O(m) surfaces, curves and edge assignments, plus the O(m²) of prism_topology. Thread
// safety: builds and returns a new Body; nothing shared, so any number of threads may call it.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why make_ring_prism refused its input. The checks run in the order of the enumerators, so for an
// input that breaks several rules the caller always gets the same, single reason.
enum class RingPrismError : std::uint8_t {
  none,           // success
  bad_tolerance,  // tol is not finite and > 0
  bad_height,     // height is not finite and > tol
  bad_ring,       // fewer than 2 edges, 2 edges that are both lines, or an edge that cannot be used
                  // (see step 3)
};

// The result of one make_ring_prism call. On success error == none and body is the solid; otherwise
// body is an empty Body.
struct RingPrismBuild {
  RingPrismError error = RingPrismError::none;
  cad::topo::Body body;
};

// The solid over `ring`, a closed profile of lines and arcs running either way.
//
// Inputs: `ring`, in the coordinates of `base` (ring x along base.x_dir, ring y along base.y_dir);
// `base`, the plane the profile lies in; `height`, the distance in mm the solid grows from the base
// plane along base.normal (must be more than tol); `tol`, the body's linear tolerance, which every
// vertex and edge takes, and which must be finite and > 0.
//
// Returns the error and, on success, the Body: 2m vertices, 3m edges, m + 2 faces with m =
// ring.edges.size(), as tabulated at the top of this file. Checks in this order: tol, height, then
// the ring (m < 2, or m == 2 with neither edge an arc, or an edge with a non-finite start point, or an
// arc with a non-finite center, radius, t0 or t1, or a radius that is not > 0, or a t1 equal to t0). A
// line edge's center, radius, t0 and t1 are never read. Not noexcept: the body's vectors may allocate.
//
// A ring of two edges is accepted when at least one is an arc: a line and an arc, or two arcs, between
// the same two points enclose an area (D-056: the D shape and the lens an outline may be). Two lines
// between two points enclose nothing and are refused; a full circle is one edge and stays
// cylinder_solid's job. The topology itself does not depend on the edge kinds — prism_topology takes
// n >= 2 — so this is where the kinds are known and the two lines get refused.
inline RingPrismBuild make_ring_prism(const cad::geom::Ring& ring, const cad::geom::Plane& base,
                                      double height, double tol) {
  RingPrismBuild out;
  if (!(std::isfinite(tol) && tol > 0.0)) {
    out.error = RingPrismError::bad_tolerance;
    return out;
  }
  if (!(std::isfinite(height) && height > tol)) {
    out.error = RingPrismError::bad_height;
    return out;
  }
  const std::size_t m = ring.edges.size();
  // Two edges need an arc: two lines between the same two points enclose nothing (D-056).
  if (m < 2 || (m == 2 && !ring.edges[0].arc && !ring.edges[1].arc)) {
    out.error = RingPrismError::bad_ring;
    return out;
  }
  for (const cad::geom::RingEdge& e : ring.edges) {
    if (!std::isfinite(e.start.x) || !std::isfinite(e.start.y)) {
      out.error = RingPrismError::bad_ring;
      return out;
    }
    if (e.arc && (!std::isfinite(e.center.x) || !std::isfinite(e.center.y) ||
                  !std::isfinite(e.radius) || !std::isfinite(e.t0) || !std::isfinite(e.t1) ||
                  !(e.radius > 0.0) || !(e.t1 > e.t0 || e.t1 < e.t0))) {
      out.error = RingPrismError::bad_ring;
      return out;
    }
  }

  const cad::math::Vec3 up = base.normal * height;
  std::vector<cad::math::Point3> q(m);
  for (std::size_t k = 0; k < m; ++k)
    q[k] = cad::geom::point_at(base, ring.edges[k].start.x, ring.edges[k].start.y);

  const std::optional<cad::topo::Body> built = prism_topology(q, up, tol);
  if (!built) {
    out.error = RingPrismError::bad_ring;
    return out;
  }
  cad::topo::Body b = *built;

  // Surfaces. Face 0 looks up, face 1 down with its in-plane y flipped to keep the frame
  // right-handed about its own normal, and every side is framed so its normal points out of the
  // solid: along cross(edge direction, base normal) for a plane, away from the axis for a cylinder.
  b.faces[0].surface = cad::topo::add_surface(
      b, cad::geom::Plane{base.origin + up, base.x_dir, base.y_dir, base.normal});
  b.faces[1].surface =
      cad::topo::add_surface(b, cad::geom::Plane{base.origin, base.x_dir, -base.y_dir, -base.normal});
  for (std::size_t k = 0; k < m; ++k) {
    const cad::geom::RingEdge& e = ring.edges[k];
    if (!e.arc) {
      const cad::math::Vec3 d = q[(k + 1) % m] - q[k];
      const std::optional<cad::geom::Plane> side =
          cad::geom::make_plane(q[k], cad::math::cross(d, base.normal), d, 0.0);
      if (!side) {
        out.error = RingPrismError::bad_ring;
        return out;
      }
      b.faces[2 + k].surface = cad::topo::add_surface(b, *side);
    } else {
      b.faces[2 + k].surface = cad::topo::add_surface(
          b, cad::geom::Cylinder{cad::geom::Plane{cad::geom::point_at(base, e.center.x, e.center.y),
                                                  base.x_dir, base.y_dir, base.normal},
                                 e.radius});
      b.faces[2 + k].reversed = e.t1 < e.t0;
    }
  }

  // Curves: the bottom ring, then the verticals, then the top ring. Every line is parametrised from
  // its v0 point by arc length, so t0 = 0 and t1 is the distance between the two vertices; a circle
  // keeps the ring edge's own angle range, since its frame is the base plane's.
  for (std::size_t k = 0; k < m; ++k) {
    const cad::geom::RingEdge& e = ring.edges[k];
    cad::topo::Edge& be = b.edges[k];
    if (!e.arc) {
      const cad::math::Point3 a = cad::topo::at(b, be.v0).point;
      const cad::math::Point3 z = cad::topo::at(b, be.v1).point;
      const std::optional<cad::geom::Line> line = cad::geom::line_through(a, z, 0.0);
      if (!line) {
        out.error = RingPrismError::bad_ring;
        return out;
      }
      be.curve = cad::topo::add_curve(b, *line);
      be.t0 = 0.0;
      be.t1 = cad::math::length(z - a);
    } else {
      const bool cw = e.t1 < e.t0;
      const cad::geom::Plane frame{cad::geom::point_at(base, e.center.x, e.center.y), base.x_dir,
                                   cw ? -base.y_dir : base.y_dir, cw ? -base.normal : base.normal};
      be.curve = cad::topo::add_curve(b, cad::geom::Circle{frame, e.radius});
      be.t0 = cw ? -e.t0 : e.t0;
      be.t1 = cw ? -e.t1 : e.t1;
    }
  }
  for (std::size_t k = 0; k < m; ++k) {
    cad::topo::Edge& be = b.edges[m + k];
    const cad::math::Point3 a = cad::topo::at(b, be.v0).point;
    const cad::math::Point3 z = cad::topo::at(b, be.v1).point;
    const std::optional<cad::geom::Line> line = cad::geom::line_through(a, z, 0.0);
    if (!line) {
      out.error = RingPrismError::bad_ring;
      return out;
    }
    be.curve = cad::topo::add_curve(b, *line);
    be.t0 = 0.0;
    be.t1 = cad::math::length(z - a);
  }
  for (std::size_t k = 0; k < m; ++k) {
    const cad::geom::RingEdge& e = ring.edges[k];
    cad::topo::Edge& be = b.edges[2 * m + k];
    if (!e.arc) {
      const cad::math::Point3 a = cad::topo::at(b, be.v0).point;
      const cad::math::Point3 z = cad::topo::at(b, be.v1).point;
      const std::optional<cad::geom::Line> line = cad::geom::line_through(a, z, 0.0);
      if (!line) {
        out.error = RingPrismError::bad_ring;
        return out;
      }
      be.curve = cad::topo::add_curve(b, *line);
      be.t0 = 0.0;
      be.t1 = cad::math::length(z - a);
    } else {
      const bool cw = e.t1 < e.t0;
      const cad::geom::Plane frame{cad::geom::point_at(base, e.center.x, e.center.y) + up,
                                   base.x_dir, cw ? -base.y_dir : base.y_dir,
                                   cw ? -base.normal : base.normal};
      be.curve = cad::topo::add_curve(b, cad::geom::Circle{frame, e.radius});
      be.t0 = cw ? -e.t0 : e.t0;
      be.t1 = cw ? -e.t1 : e.t1;
    }
  }

  out.body = std::move(b);
  return out;
}

}  // namespace cad::ops
