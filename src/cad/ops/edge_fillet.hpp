// edge_fillet.hpp — add_edge_fillet: replace a straight edge where two plane faces meet at a right
// angle with a quarter cylinder of the given radius, tangent to both faces (T-364, D-048). This is
// the kernel step behind `fillet` from the SPEC's MVP list (§4.1), for the first and commonest
// edge — the outside edge of a block. A later task calls it from an op.
//
//     block 100 x 60 x 20, the edge from (0,0,0) to (100,0,0), radius 5:
//     a new last face on the cylinder of radius 5 about the line y = 5, z = 5;
//     volume 120000 - (25 - pi * 25 / 4) * 100.
//
// How it is the chamfer with two curves and one surface replaced. Between square faces a fillet of
// radius r touches each face r from the edge, exactly where add_edge_chamfer
// (cad/ops/edge_chamfer.hpp) puts the two long edges of its strip of size r. So the fillet's
// topology is that chamfer's and only three entities differ: the strip's plane becomes the quarter
// cylinder, and the strip's two short end edges become quarter circles. The two long edges stay the
// straight lines add_edge_chamfer gave them — they are where the cylinder touches the two faces.
// One cut, tested once, serves both ops.
//
// The steps, in this order:
//   1. the edge must be in range and alive, a straight line with two different ends — else bad_edge;
//   2. `radius` must be finite and greater than `tol` — else bad_radius;
//   3. the faces of the edge's own coedge and of its partner must be two different plane faces; na
//     and nb are their outward normals (the plane's normal, negated when the face is reversed);
//   4. not_square unless |dot(na, nb)| * radius <= tol;
//   5. d is the unit vector along the edge from the coedge's start vertex to its end vertex,
//     in_a = cross(na, d) and in_b = cross(d, nb) the unit directions r inside face a and face b;
//   6. the cut runs on a copy of the body: add_edge_chamfer(work, edge, radius, tol). Its concave,
//     bad_corner and too_big are reported as themselves, any other of its errors as bad_edge;
//   7. the axis passes through axis0 = ps + in_a * radius + in_b * radius along d — one radius
//     inside each face, so the cylinder of that radius about it is tangent to both;
//   8. the strip's loop must be the four coedges add_edge_chamfer builds; the two of them that are
//     neither the given edge nor the chamfer's new edge are the end edges, and each must be square
//     to d — else bad_corner. Both are checked before either is changed;
//   9. each end edge becomes a quarter circle: centre = axis0 + d * dot(p0 - axis0, d), frame
//     x_dir from the centre to p0, normal cross(x_dir, w) with w = p1 - centre, t from 0 to
//     atan2(dot(w, y_dir), dot(w, x_dir)), a quarter turn;
//  10. the strip becomes the cylinder of that radius about that axis, with x_dir = in_a * -1.0 and
//     the axis as normal, and with reversed = false: the outward side of a round outside corner is
//     the outside of its cylinder;
//  11. b is replaced by the copy, and the result holds the fillet face and the two faces it joins.
//
// What is refused, and why. not_square: between faces at another angle the tangent lines are not r
// from the edge and the axis is elsewhere; that case gets its own task. The test is a length — how
// far the faces are off square over one radius — so it uses the caller's tol and no angle
// tolerance. concave: an inside corner, where the round would add material. bad_corner for an end
// that is not square to the edge: there the fillet would end in an ellipse, which the body's writers
// do not take. too_big: the radius would use up an end edge. Anything else about the edge — not
// alive, not a line, both ends the same vertex, a zero length, faces that are not two different
// planes, a strip that is not the four-coedge loop the chamfer builds — is bad_edge.
//
// What it does not test: whether what it removes crosses a hole or a pocket. That is the caller's
// test — the chamfer's wedge of the same size contains everything a fillet removes.
//
// Entity order (D-009): add_edge_chamfer's, then two circles and one cylinder. The fillet is the
// last face.
//
// Cost: one body copy plus O(1). The copy is needed because the squareness of the ends is known only
// after the cut and a refusal must leave the body as it was; it is linear in the body's size, and a
// fillet is not an inner-loop operation. Thread safety: add_edge_fillet changes only b.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/edge_chamfer.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why add_edge_fillet refused.
enum class EdgeFilletError : std::uint8_t {
  none,        // 0 — the fillet was built
  bad_edge,    // 1 — not a live straight edge with two different ends
  bad_radius,  // 2 — radius not finite and > tol
  not_planes,  // 3 — its two faces are not two different plane faces
  not_square,  // 4 — the two faces are not at a right angle
  concave,     // 5 — not an outside corner
  bad_corner,  // 6 — an end of the edge is not a plain corner square to the edge
  too_big,     // 7 — the radius would use up an end edge
};

// The result of add_edge_fillet. On error only `error` is set.
struct EdgeFilletBuild {
  EdgeFilletError error = EdgeFilletError::none;
  cad::topo::FaceId fillet;  // the new face (the last face of the body)
  cad::topo::FaceId face_a;  // the face of the edge's own coedge
  cad::topo::FaceId face_b;  // the partner's face
};

// Round the outside edge `edge` of `b` with a quarter cylinder of radius `radius` mm, tangent to the
// two plane faces it joins. `tol` mm is the caller's tolerance: it decides how far apart the ends of
// the edge may be (a shorter edge is bad_edge), how off square the two faces and the ends of the
// edge may be (beyond it: not_square and bad_corner), and the smallest radius accepted.
// On success b holds the new face as its last face and the result holds its handle plus the two
// faces it joins; the error is EdgeFilletError::none. On any error b is unchanged and the result
// holds only the error. See the file header for the steps, what is refused and what is not tested.
inline EdgeFilletBuild add_edge_fillet(cad::topo::Body& b, cad::topo::EdgeId edge, double radius,
                                       double tol) {
  namespace m = cad::math;
  namespace t = cad::topo;
  EdgeFilletBuild out;

  if (!t::in_range(b, edge) || !t::at(b, edge).alive) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  const t::Edge ee = t::at(b, edge);
  if (ee.v0 == ee.v1 || ee.curve.kind != t::CurveKind::line || !t::in_range(b, ee.curve)) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  if (!(std::isfinite(radius) && radius > tol)) {
    out.error = EdgeFilletError::bad_radius;
    return out;
  }
  if (!t::in_range(b, ee.coedge) || !t::in_range(b, t::at(b, ee.coedge).partner)) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  const t::Coedge c1 = t::at(b, ee.coedge);
  const t::Coedge c2 = t::at(b, c1.partner);
  if (!t::in_range(b, c1.loop) || !t::in_range(b, c2.loop)) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  const t::FaceId fa = t::at(b, c1.loop).face;
  const t::FaceId fb = t::at(b, c2.loop).face;
  if (!t::in_range(b, fa) || !t::in_range(b, fb) || fa == fb) {
    out.error = EdgeFilletError::not_planes;
    return out;
  }
  const t::Face face_a = t::at(b, fa);
  const t::Face face_b = t::at(b, fb);
  if (!t::in_range(b, face_a.surface) || !t::in_range(b, face_b.surface) ||
      face_a.surface.kind != t::SurfaceKind::plane ||
      face_b.surface.kind != t::SurfaceKind::plane) {
    out.error = EdgeFilletError::not_planes;
    return out;
  }
  const cad::geom::Plane plane_a = b.planes[face_a.surface.index];
  const cad::geom::Plane plane_b = b.planes[face_b.surface.index];
  const m::Vec3 na = face_a.reversed ? -plane_a.normal : plane_a.normal;
  const m::Vec3 nb = face_b.reversed ? -plane_b.normal : plane_b.normal;
  if (std::fabs(m::dot(na, nb)) * radius > tol) {
    out.error = EdgeFilletError::not_square;
    return out;
  }
  const t::VertexId vs = c1.reversed ? ee.v1 : ee.v0;
  const t::VertexId vt = c1.reversed ? ee.v0 : ee.v1;
  if (!t::in_range(b, vs) || !t::in_range(b, vt)) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  const m::Point3 ps = t::at(b, vs).point;
  const m::Point3 pt = t::at(b, vt).point;
  const m::Vec3 along = pt - ps;
  const double len = m::length(along);
  if (!(len > tol)) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  const m::Vec3 d = along * (1.0 / len);
  const m::Vec3 in_a = m::cross(na, d);
  const m::Vec3 in_b = m::cross(d, nb);

  t::Body work = b;
  const EdgeChamferBuild cf = add_edge_chamfer(work, edge, radius, tol);
  if (cf.error != EdgeChamferError::none) {
    out.error = (cf.error == EdgeChamferError::concave)     ? EdgeFilletError::concave
                : (cf.error == EdgeChamferError::bad_corner) ? EdgeFilletError::bad_corner
                : (cf.error == EdgeChamferError::too_big)    ? EdgeFilletError::too_big
                                                             : EdgeFilletError::bad_edge;
    return out;
  }

  const m::Point3 axis0 = ps + in_a * radius + in_b * radius;

  if (!t::in_range(work, cf.chamfer) || !t::in_range(work, t::at(work, cf.chamfer).first_loop)) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }
  const t::CoedgeId first = t::at(work, t::at(work, cf.chamfer).first_loop).first;
  t::CoedgeId ends[2] = {};
  int nend = 0;
  t::CoedgeId cur = first;
  for (int i = 0; i < 4; ++i) {
    if (!t::in_range(work, cur)) {
      out.error = EdgeFilletError::bad_edge;
      return out;
    }
    const t::Coedge c = t::at(work, cur);
    if (c.edge != edge && c.edge != cf.edge) {
      if (nend == 2) {
        out.error = EdgeFilletError::bad_edge;
        return out;
      }
      ends[nend++] = cur;
    }
    cur = c.next;
  }
  if (nend != 2 || cur != first) {
    out.error = EdgeFilletError::bad_edge;
    return out;
  }

  for (int i = 0; i < 2; ++i) {
    const t::EdgeId xid = t::at(work, ends[i]).edge;
    if (!t::in_range(work, xid)) {
      out.error = EdgeFilletError::bad_edge;
      return out;
    }
    const t::Edge x = t::at(work, xid);
    if (!t::in_range(work, x.v0) || !t::in_range(work, x.v1)) {
      out.error = EdgeFilletError::bad_edge;
      return out;
    }
    const m::Point3 p0 = t::at(work, x.v0).point;
    const m::Point3 p1 = t::at(work, x.v1).point;
    if (std::fabs(m::dot(p1 - p0, d)) > tol) {
      out.error = EdgeFilletError::bad_corner;
      return out;
    }
  }

  for (int i = 0; i < 2; ++i) {
    const t::EdgeId xid = t::at(work, ends[i]).edge;
    const t::Edge x = t::at(work, xid);
    const m::Point3 p0 = t::at(work, x.v0).point;
    const m::Point3 p1 = t::at(work, x.v1).point;
    const m::Point3 centre = axis0 + d * m::dot(p0 - axis0, d);
    const m::Vec3 xd = (p0 - centre) * (1.0 / radius);
    const m::Vec3 w = p1 - centre;
    const std::optional<m::Vec3> n = m::normalized(m::cross(xd, w), 0.0);
    if (!n) {
      out.error = EdgeFilletError::bad_corner;
      return out;
    }
    const m::Vec3 yd = m::cross(*n, xd);
    const t::CurveRef circle =
        t::add_curve(work, cad::geom::Circle{cad::geom::Plane{centre, xd, yd, *n}, radius});
    t::Edge& ex = t::at(work, xid);
    ex.curve = circle;
    ex.t0 = 0.0;
    ex.t1 = std::atan2(m::dot(w, yd), m::dot(w, xd));
  }

  const m::Vec3 x0 = in_a * -1.0;
  const t::SurfaceRef cyl = t::add_surface(
      work, cad::geom::Cylinder{cad::geom::Plane{axis0, x0, m::cross(d, x0), d}, radius});
  t::Face& strip = t::at(work, cf.chamfer);
  strip.surface = cyl;
  strip.reversed = false;

  b = std::move(work);
  out.fillet = cf.chamfer;
  out.face_a = cf.face_a;
  out.face_b = cf.face_b;
  return out;
}

}  // namespace cad::ops
