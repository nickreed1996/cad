// through_exit.hpp — find_exit_face: the face a through hole comes out of, and the depth to it.
//
// What it finds. A hole cut with `depth through` (D-065 point 2) goes from its access face F straight
// in along F's plane normal N and stops at the first face it comes out of. This finds that face and
// the distance from F's plane to its plane: the depth such a cut needs, because the material ends
// there.
//
// The rule. With P = F's plane, N = P.normal and top = point_at(P, ring.edges[0].start.x,
// ring.edges[0].start.y), every face e of b in index order other than F, live, unreversed and on a
// plane in range, is a candidate when
//   1. dot(E.normal, N) <= -1 + 1e-12, with E = e's plane: exactly opposite;
//   2. d = dot(P.origin - E.origin, N) > tol: E lies below F;
//   3. detail::in_face_region(b, e, E, project(E, top - N * d), tol): the ring's point, pushed
//      straight down from top to E, lies in e's region.
// The nearest candidate wins, because the hole stops where the material does. At equal depths the
// lower index is kept.
//
// Why exactly opposite. A through hole of a recess is straight along N, so it can only come out of a
// face that faces back along N; a slanted face would need a cut in a different direction.
//
// Why a strict < and index order. Both make the choice the same in every build and thread count:
// the faces are visited in index order and a later face replaces an earlier one only when it is
// strictly nearer (D-004).
//
// What it does not do. Only unreversed plane faces whose surface is in range are candidates: a
// slanted plane is refused by test 1 and a curved face (cylinder, cone, sphere, torus) is skipped,
// so a hole that would leave the body through a curved wall gets no exit face here. The ring's
// closure, simplicity and orientation are not rechecked; the ring constructors of ring2.hpp own
// those.
//
// Cost: O(faces + their edges). Thread safety: reads b only, so concurrent calls on a shared body
// are safe.
//
// Decisions: D-065 (through depth), D-004 (reproducible results).
#pragma once

#include <array>
#include <cmath>
#include <cstddef>

#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// The face a through hole lands on, as found by find_exit_face.
struct ExitFace {
  cad::topo::FaceId face;  // invalid when there is none
  double depth = 0.0;      // the distance from the access face's plane to its plane
};

namespace detail {

// Is q (a point in E's frame) in face e's region: inside its first loop, outside every other.
// The loops are taken in list order from first_loop along next, the first being the outer one. A loop
// of exactly one coedge (its first coedge's next is itself) whose edge's curve is a circle in range —
// a disc's rim, the wall of an earlier hole — is judged by distance: with (cu, cv) =
// project(E, C.frame.origin) and r the distance from q to (cu, cv), the outer loop passes only when
// r < C.radius - tol, any other only when r > C.radius + tol. Its vertex polygon is a single point,
// so the polygon test would say nothing about it (D-065 point 2), and tol keeps a point on the rim
// out of both faces. Every other loop is judged by point_in_polygon of loop_polygon(b, E, l): the
// outer loop passes only when q is inside it, any other only when q is outside. Returns false at the
// first failure and false for a face with no loop; true when every loop passed. tol is a distance in
// E's units, finite and > 0 for the calls find_exit_face makes. Reads b only.
inline bool in_face_region(const cad::topo::Body& b, cad::topo::FaceId e,
                           const cad::geom::Plane& E, cad::math::Point2 q, double tol) {
  namespace t = cad::topo;
  const t::LoopId first_loop = t::at(b, e).first_loop;
  if (!first_loop.valid()) {
    return false;
  }
  bool outer = true;
  for (t::LoopId l = first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId c0 = t::at(b, l).first;
    if (c0.valid() && (t::at(b, c0).next == c0)) {
      const t::Edge& ed = t::at(b, t::at(b, c0).edge);
      if (ed.curve.kind == t::CurveKind::circle && t::in_range(b, ed.curve)) {
        const cad::geom::Circle& C = b.circles[ed.curve.index];
        const std::array<double, 2> cv = cad::geom::project(E, C.frame.origin);
        const double r = cad::math::distance(q, cad::math::Point2{cv[0], cv[1]});
        const bool ok = outer ? (r < C.radius - tol) : (r > C.radius + tol);
        if (!ok) {
          return false;
        }
        outer = false;
        continue;
      }
    }
    const cad::math::Containment c = cad::math::point_in_polygon(loop_polygon(b, E, l), q);
    const bool ok = outer ? (c == cad::math::Containment::inside)
                          : (c == cad::math::Containment::outside);
    if (!ok) {
      return false;
    }
    outer = false;
  }
  return true;
}

}  // namespace detail

// The face a through hole cut at `face` comes out of, and the depth to it (D-065 point 2): the
// nearest plane face of b, other than `face` itself, that faces exactly back along the access face's
// normal and holds the ring's first start point pushed straight down to it.
// Inputs: b, the body, read only; face, the access face — live, not reversed, on a plane in range;
// ring, the profile, whose edges[0].start is the point followed, in the access face's (u, v);
// tol, a distance in b's length units, which must be finite and > 0 — the clearance of the region
// test and the least depth a face may be below the access face to count.
// Returns the face and its depth (the distance from the access face's plane to its plane, always
// > tol). An invalid face with depth 0 when tol is not finite and > 0, the ring has no edges, the
// access face is unusable, or no face of b qualifies — including a body whose exit would be a
// slanted or curved face. At equal depths the lower-indexed face is kept (D-004).
// Cost: O(faces + their edges).
inline ExitFace find_exit_face(const cad::topo::Body& b, cad::topo::FaceId face,
                               const cad::geom::Ring& ring, double tol) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  const ExitFace none{};
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    return none;
  }
  if (ring.edges.empty()) {
    return none;
  }
  if (!t::in_range(b, face)) {
    return none;
  }
  const t::Face& f = t::at(b, face);
  if (!f.alive || f.reversed || f.surface.kind != t::SurfaceKind::plane ||
      !t::in_range(b, f.surface)) {
    return none;
  }
  const g::Plane P = b.planes[f.surface.index];
  const g::Vec3 N = P.normal;
  const cad::math::Point3 top = g::point_at(P, ring.edges[0].start.x, ring.edges[0].start.y);
  ExitFace best{};
  bool kept = false;
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    if (i == static_cast<std::size_t>(face.index)) {
      continue;
    }
    const t::FaceId e = t::make_handle<t::FaceTag>(i);
    const t::Face& ef = t::at(b, e);
    if (!ef.alive || ef.reversed || ef.surface.kind != t::SurfaceKind::plane ||
        !t::in_range(b, ef.surface)) {
      continue;
    }
    const g::Plane E = b.planes[ef.surface.index];
    if (!(cad::math::dot(E.normal, N) <= -1.0 + 1e-12)) {
      continue;
    }
    const double d = cad::math::dot(P.origin - E.origin, N);
    if (!(d > tol)) {
      continue;
    }
    const std::array<double, 2> uv = g::project(E, top - N * d);
    if (!detail::in_face_region(b, e, E, cad::math::Point2{uv[0], uv[1]}, tol)) {
      continue;
    }
    if (!kept || d < best.depth) {
      best = ExitFace{e, d};
      kept = true;
    }
  }
  return best;
}

}  // namespace cad::ops
