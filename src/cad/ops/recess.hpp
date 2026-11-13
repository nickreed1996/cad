// recess.hpp — add_recess: gives the entities of a recess their geometry. T-131; the feature itself is
// docs/algorithms/recess.md, its topology src/cad/ops/recess_topology.hpp (T-130).
//
// What a recess is and why it is built directly. A recess is a closed profile of lines and arcs lying
// strictly inside one planar face, swept straight into the body along that face's inward normal: the
// face gains a hole loop, the profile gets one wall face per edge and a floor at the bottom. The SPEC §0
// bracket needs it twice — the `cable_slot` with `corner_radius 3` (m = 8: 4 lines and 4 quarter arcs,
// so 4 plane walls and 4 quarter-cylinder walls) and the four `mount` holes (m = 1: one cylinder wall
// closed at both ends by a circle edge). booleans.md phase 2 (general booleans with cylinders) is the
// plan for features that cross edges or other features, and it is a large job: closed intersection
// curves with no vertices, arcs in the 2D splitting, curved faces in classification. For a profile that
// lies inside one face with nothing else nearby, the Euler operators of cad/topo/euler.hpp build the
// same result exactly and with no intersection computation at all, which is what add_recess_topology
// does and what this file then labels with surfaces and curves.
//
// Inputs. `face` is a live planar face of `b` that is not reversed. `ring` is a T-129 ring
// (cad/geom/ring2.hpp) given in the (u, v) coordinates of that face's plane frame P = b.planes[surface
// .index], anticlockwise seen from outside the body; because the face is not reversed, the face's
// outward normal is P.normal. `depth` is a positive finite distance measured along -P.normal. The ring
// is only read: its edge starts become the ring's 3D points, and an arc edge's center, radius and angles
// are copied into the wall surface and the two circle curves, so the ring's own parameters stay the
// parameters of the geometry that replaces it.
//
// The surfaces (step 3). add_recess_topology's mef copied the original face's surface and sense into
// every new face, so both `surface` and `reversed` are overwritten for the floor and every wall:
//   floor: P's frame moved by down = P.normal * (-depth), same x_dir, y_dir and normal, reversed false.
//     The floor is parallel to the face and its outward normal is P.normal, up out of the recess.
//   wall over a line edge k: the plane through q[k] whose normal is cross(P.normal, d), d = q[k+1] - q[k]
//     (mod m), built with make_plane and x_hint d so its x_dir is the ring direction. For an
//     anticlockwise ring cross(P.normal, d) points to the ring's interior, i.e. into the recess, so the
//     wall's outward normal is that vector and reversed is false.
//   wall over an arc edge k: the cylinder whose axis is the arc's center line along P.normal, radius the
//     arc's radius, in P's frame, reversed true. A cylinder's normal points away from its axis; the
//     recess is inside the cylinder and the body's material outside it, so the face's outward normal has
//     to point at the axis — hence the flip.
//
// The curves (step 4). Every new edge gets a curve, a t0 and a t1. A line curve runs from the edge's own
// v0 to its v1 (t0 = 0, t1 = |v1 - v0|), so the parameter is distance along the direction that edge
// already runs; verticals and the edges over a ring line use it. An edge over a ring arc gets the circle
// of that arc — at P's level on top, moved by down at the bottom — in a frame whose normal and y_dir are
// either P's or both negated. Negating them turns the circle's parameter the other way: the point at s of
// the flipped circle is the point at 2 pi - s of P's circle. That flip is applied to exactly the two
// edges that run against the ring — top_edges[m-1], the cap's closing edge, which runs Q0 -> Q(m-1)
// (recess_topology.hpp, "the rings that result"), and, when m == 1, bottom_edges[0], the floor's loop
// being the reversed coedge of the single closed ring edge. Those two run from the ring arc's end to its
// start, so with P's frame their range would be decreasing, which G1 of cad/topo/validate_geometry.hpp
// rejects; with the flipped frame t0 = 2 pi - t1 and t1 = 2 pi - t0 keep t0 < t1, and a closed edge
// (m == 1, whose ring arc is the full circle of circle_ring: t0 = 0, t1 = 2 pi, both exactly
// representable as kTwoPi) spans exactly 0 .. 2 pi, the one-turn G1 holds for a closed circular edge.
// Every other edge runs with the ring and takes the ring edge's own t0 and t1 unchanged.
//
// Order and reproducibility. Surfaces are appended floor first, then walls 0 .. m-1; curves top_edges
// 0 .. m-1, then bottom_edges 0 .. m-1, then verticals 0 .. m-1. The order is fixed, not incidental: the
// position of a surface or curve is its index in its kind's array (D-009, creation order is entity
// order), and a fixed order is what makes the body and any output derived from it bit-identical between
// runs (D-004). All arithmetic here is + - * /, std::sqrt and std::isfinite, so the geometry is exact in
// the D-004 sense apart from the two normalizations inside make_plane and line_through.
//
// Preconditions, not checked here. The conditions of recess.md — the ring is valid as made by T-129's
// constructors, lies strictly inside the face, and the swept volume meets no other face of the body —
// belong to a later task (recess_check.hpp). They are preconditions of the dereferenced make_plane and
// line_through calls too: a zero-length ring edge or a zero depth would leave a direction undefined
// (bad_depth and the ring's own construction rule those out).
//
// Cost: O(m) geometry on top of add_recess_topology's cost. Thread safety: writes b and nothing else, no
// global state, not noexcept (the body's vectors may allocate). References into b are taken only after
// the last append that could move that array (the reallocation hazard, cad/topo/body.hpp).
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why add_recess failed. none on success. On failure the body is unchanged.
enum class RecessError : std::uint8_t {
  none,
  bad_face,       // face not in range or not alive
  not_planar,     // its surface is not a plane in range (kind != plane, or !t::in_range(b, surface))
  reversed_face,  // the face is reversed (its outward normal would be -plane.normal)
  bad_depth,      // depth not finite and > 0
  bad_ring,       // no edges, or one edge that is not an arc
  topology,       // add_recess_topology refused (the face has no usable outer loop)
};

// On success error == none and topo the entities made (add_recess_topology's result); on failure topo
// is empty (default).
struct RecessBuild {
  RecessError error = RecessError::none;
  RecessTopology topo;
};

// Cut ring (in the face's plane coordinates u, v; anticlockwise) depth deep into face.
inline RecessBuild add_recess(cad::topo::Body& b, cad::topo::FaceId face, const cad::geom::Ring& ring,
                              double depth) {
  namespace g = cad::geom;
  namespace t = cad::topo;
  RecessBuild out;

  // 1. The checks, in the order of RecessError.
  if (!t::in_range(b, face) || !t::at(b, face).alive) {
    out.error = RecessError::bad_face;
    return out;
  }
  const t::SurfaceRef surf = t::at(b, face).surface;
  if (surf.kind != t::SurfaceKind::plane || !t::in_range(b, surf)) {
    out.error = RecessError::not_planar;
    return out;
  }
  if (t::at(b, face).reversed) {
    out.error = RecessError::reversed_face;
    return out;
  }
  if (!std::isfinite(depth) || !(depth > 0.0)) {
    out.error = RecessError::bad_depth;
    return out;
  }
  const std::size_t m = ring.edges.size();
  if (m == 0 || (m == 1 && !ring.edges[0].arc)) {
    out.error = RecessError::bad_ring;
    return out;
  }

  // 2. The face's plane (a copy: the appends below may reallocate), the down vector, the ring points.
  const g::Plane P = b.planes[surf.index];
  const g::Vec3 down = P.normal * (-depth);
  std::vector<cad::math::Point3> q(m);
  for (std::size_t k = 0; k < m; ++k) {
    q[k] = g::point_at(P, ring.edges[k].start.x, ring.edges[k].start.y);
  }
  const std::optional<RecessTopology> built = add_recess_topology(b, face, q, down);
  if (!built) {
    out.error = RecessError::topology;
    return out;
  }
  const RecessTopology& tp = *built;

  // 3. The floor surface.
  const g::Plane floor_plane{P.origin + down, P.x_dir, P.y_dir, P.normal};
  t::at(b, tp.floor).surface = t::add_surface(b, floor_plane);
  t::at(b, tp.floor).reversed = false;

  // 3. The wall surfaces, one per ring edge. A line wall's normal cross(P.normal, d) points to the
  // ring's interior for an anticlockwise ring — into the recess — so it is already the outward normal
  // and the face stays unreversed; a cylinder's normal points away from its axis, and the recess is
  // inside it, so an arc wall is reversed to make its outward normal point at the axis.
  for (std::size_t k = 0; k < m; ++k) {
    const g::RingEdge& re = ring.edges[k];
    if (!re.arc) {
      const g::Vec3 d = q[(k + 1) % m] - q[k];
      const g::Plane wall = *g::make_plane(q[k], cad::math::cross(P.normal, d), d, 0.0);
      t::at(b, tp.walls[k]).surface = t::add_surface(b, wall);
      t::at(b, tp.walls[k]).reversed = false;
    } else {
      const g::Cylinder wall{
          g::Plane{g::point_at(P, re.center.x, re.center.y), P.x_dir, P.y_dir, P.normal}, re.radius};
      t::at(b, tp.walls[k]).surface = t::add_surface(b, wall);
      t::at(b, tp.walls[k]).reversed = true;
    }
  }

  // The line curve of one edge: along the edge from its v0, t0 = 0, t1 the length.
  const auto set_line = [&](t::EdgeId id) {
    t::Edge& e = t::at(b, id);
    const cad::math::Point3 a = t::at(b, e.v0).point;
    const cad::math::Point3 z = t::at(b, e.v1).point;
    const g::Line c = *g::line_through(a, z, 0.0);
    const double t1 = cad::math::length(z - a);
    e.curve = t::add_curve(b, c);
    e.t0 = 0.0;
    e.t1 = t1;
  };

  // The circle curve of the top or bottom edge over ring edge k, with (top) or without (bottom) the
  // floor offset, running with the ring or against it.
  const auto set_circle = [&](t::EdgeId id, std::size_t k, bool bottom, bool against) {
    const g::RingEdge& re = ring.edges[k];
    cad::math::Point3 c = g::point_at(P, re.center.x, re.center.y);
    if (bottom) {
      c = c + down;
    }
    // With the ring the frame is P's, so the curve's parameter is the ring edge's angle. Against the
    // ring the frame's y_dir and normal are negated, which runs the circle the other way — the point at
    // s is the point at 2 pi - s in P's frame — and turns the decreasing range ring edge k would give an
    // edge running backwards (t1 down to t0) into the increasing 2 pi - t1 up to 2 pi - t0 that G1 of
    // cad/topo/validate_geometry.hpp needs.
    g::Circle cir;
    double t0 = 0.0;
    double t1 = 0.0;
    if (against) {
      cir = g::Circle{g::Plane{c, P.x_dir, -P.y_dir, -P.normal}, re.radius};
      t0 = g::kTwoPi - re.t1;
      t1 = g::kTwoPi - re.t0;
    } else {
      cir = g::Circle{g::Plane{c, P.x_dir, P.y_dir, P.normal}, re.radius};
      t0 = re.t0;
      t1 = re.t1;
    }
    t::Edge& e = t::at(b, id);
    e.curve = t::add_curve(b, cir);
    e.t0 = t0;
    e.t1 = t1;
  };

  // 4. The curves: top edges, bottom edges, verticals, in that fixed order. Only two circle edges run
  // against the ring: top_edges[m-1], the cap's closing edge, which runs Q0 -> Q(m-1), and — when the
  // ring is one closed circle — bottom_edges[0], whose loop is that edge's reversed coedge. Both get the
  // flipped frame; every other edge runs with the ring.
  for (std::size_t k = 0; k < m; ++k) {
    if (ring.edges[k].arc) {
      set_circle(tp.top_edges[k], k, false, k == m - 1);
    } else {
      set_line(tp.top_edges[k]);
    }
  }
  for (std::size_t k = 0; k < m; ++k) {
    if (ring.edges[k].arc) {
      set_circle(tp.bottom_edges[k], k, true, m == 1 && k == 0);
    } else {
      set_line(tp.bottom_edges[k]);
    }
  }
  for (std::size_t k = 0; k < m; ++k) {
    set_line(tp.verticals[k]);
  }

  out.topo = tp;
  return out;
}

}  // namespace cad::ops
