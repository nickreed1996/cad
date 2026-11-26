// Chamfer on a straight edge where two plane faces meet at an outside corner: the long edge of a
// block, the upright edge of a prism. op edge_break (T-310) does the round rim; this is the other
// common edge, and a later task calls it from that op's runner.
//
// The chamfer is set back the same distance `size` in both faces, measured square to the edge.
// Example: block 100 x 60 x 20, the edge from (0,0,0) to (100,0,0), size 2. The chamfer is the new
// face through (0,2,0) (100,2,0) (100,0,2) (0,0,2); volume 120000 - 200.
//
// The corner. A is the face of the edge's own coedge, B the partner's face; na, nb their outward
// normals; d the unit vector from the edge's start vertex vs to its end vertex vt. In each face the
// direction square to the edge and pointing into the face is in_a = cross(na, d) and
// in_b = cross(d, nb). At each end two end edges leave the corner, one in each face: e_as and e_at
// (in A, at vs and vt), e_bs and e_bt (in B, at vs and vt). The setback point on an end edge is the
// point of it `size` square to the edge: qa_s on e_as and qa_t on e_at, qb_s on e_bs and qb_t on
// e_bt. An end edge that is not square to the chamfered edge is cut where it is `size` from the
// edge, which is size / sn along it, sn being the sine of the corner's angle in that face.
//
//   Cross-section square to the edge at the s end, schematic (the edge is the point s):
//
//     face A  ----------------------------
//                        ^ in_a
//                        |
//                        o qa_s   on A's end edge e_as
//     -----------------s
//                       / o qb_s  on B's end edge e_bs
//                      /
//     face B  ---------
//
// So the two new long edges are parallel to the old one and `size` from it, and the chamfer is a
// plane: its normal is along na + nb, leaning equally to both faces, and where the faces are square
// to each other it is at 45 degrees.
//
// Three topology steps, because face A needs none: its corner vertices are simply moved along A's
// end edges, which takes the given edge with them. Only B gets two new vertices (semv on e_bs and
// e_bt) and the edge between them (mef), and the strip cut off B becomes the chamfer. Entity order
// (D-009): two vertices, then edges and faces as semv, semv, mef append them, so the chamfer is
// always the last face of the body.
//
// Refused, not guessed: an edge that is not a live straight edge with two different ends (bad_edge);
// a size that is not finite and > tol (bad_size); two faces that are not two different plane faces
// (not_planes); an inside corner, where the same construction would add material (concave); an end
// that is not a plain corner of three straight edges, because a corner turning away (sn <= 0), one
// with more than three edges, or an arc end edge needs a different cut (bad_corner); a setback that
// would use up an end edge (too_big).
//
// This op does not test whether the strip it removes from A and B crosses a hole or a pocket in
// those faces; that is the caller's test (a later task).
//
// Cost O(1) besides the appends to the body. Changes only b, so it is safe to call on a body no
// other thread is using.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why add_edge_chamfer refused, or none on success.
enum class EdgeChamferError : std::uint8_t {
  none = 0,      // success
  bad_edge = 1,  // not a live straight edge with two different ends
  bad_size = 2,  // size not finite and > tol
  not_planes = 3,    // its two faces are not two different plane faces
  concave = 4,       // not an outside corner
  bad_corner = 5,    // an end of the edge is not a plain corner of three straight edges
  too_big = 6,       // the setback would use up an end edge
};

// The result of add_edge_chamfer. On error the body is unchanged and only `error` is set.
struct EdgeChamferBuild {
  EdgeChamferError error = EdgeChamferError::none;
  cad::topo::FaceId chamfer;  // the new face (the last face of the body)
  cad::topo::FaceId face_a;   // the face of the edge's own coedge: it still holds the given edge
  cad::topo::FaceId face_b;   // the partner's face: it holds the new edge
  cad::topo::EdgeId edge;     // the new edge, between the chamfer and face_b
};

// Cut a chamfer of setback `size` on the straight edge `edge` where two plane faces meet at an
// outside corner of the body `b`.
//
// Inputs: `edge` an edge of `b`; `size` the setback in each face, square to the edge, in mm, which
// must be finite and > `tol`; `tol` a length in mm, used for every comparison here including the
// setback along an end edge (`sn`, a pure number, is the only thing compared with 0).
//
// Returns the new face and the new edge, and the two faces it chamfered. On any error the body is
// unchanged and the result holds only the error: all checks come before the first change.
inline EdgeChamferBuild add_edge_chamfer(cad::topo::Body& b, cad::topo::EdgeId edge, double size,
                                         double tol) {
  namespace t = cad::topo;
  namespace m = cad::math;
  EdgeChamferBuild out{};
  if (!t::in_range(b, edge)) {
    out.error = EdgeChamferError::bad_edge;
    return out;
  }
  if (!t::at(b, edge).alive) {
    out.error = EdgeChamferError::bad_edge;
    return out;
  }
  const t::Edge ee = t::at(b, edge);
  if (ee.v0 == ee.v1) {
    out.error = EdgeChamferError::bad_edge;
    return out;
  }
  if (ee.curve.kind != t::CurveKind::line) {
    out.error = EdgeChamferError::bad_edge;
    return out;
  }
  if (!t::in_range(b, ee.curve)) {
    out.error = EdgeChamferError::bad_edge;
    return out;
  }
  if (!std::isfinite(size) || !(size > tol)) {
    out.error = EdgeChamferError::bad_size;
    return out;
  }
  const t::Coedge c1 = t::at(b, ee.coedge);
  const t::Coedge c2 = t::at(b, c1.partner);
  const t::FaceId fa = t::at(b, c1.loop).face;
  const t::FaceId fb = t::at(b, c2.loop).face;
  if (fa == fb) {
    out.error = EdgeChamferError::not_planes;
    return out;
  }
  const t::Face rfa = t::at(b, fa);
  const t::Face rfb = t::at(b, fb);
  if (rfa.surface.kind != t::SurfaceKind::plane) {
    out.error = EdgeChamferError::not_planes;
    return out;
  }
  if (rfb.surface.kind != t::SurfaceKind::plane) {
    out.error = EdgeChamferError::not_planes;
    return out;
  }
  if (!t::in_range(b, rfa.surface) || !t::in_range(b, rfb.surface)) {
    out.error = EdgeChamferError::not_planes;
    return out;
  }
  const cad::geom::Plane pa = b.planes[rfa.surface.index];
  const cad::geom::Plane pb = b.planes[rfb.surface.index];
  const m::Vec3 na = rfa.reversed ? -pa.normal : pa.normal;
  const m::Vec3 nb = rfb.reversed ? -pb.normal : pb.normal;
  const t::VertexId vs = c1.reversed ? ee.v1 : ee.v0;
  const t::VertexId vt = c1.reversed ? ee.v0 : ee.v1;
  const m::Point3 ps = t::at(b, vs).point;
  const m::Point3 pt = t::at(b, vt).point;
  const m::Vec3 vec = pt - ps;
  const double len = m::length(vec);
  if (!(len > tol)) {
    out.error = EdgeChamferError::bad_edge;
    return out;
  }
  const m::Vec3 d = vec * (1.0 / len);
  const m::Vec3 in_a = m::cross(na, d);
  const m::Vec3 in_b = m::cross(d, nb);
  if (!(m::dot(in_a, nb) < -tol)) {
    out.error = EdgeChamferError::concave;
    return out;
  }
  const t::CoedgeId as_ = c1.prev;
  const t::CoedgeId a_t = c1.next;
  const t::CoedgeId bs = c2.next;
  const t::CoedgeId bt = c2.prev;
  if (t::at(b, t::at(b, bs).partner).next != t::at(b, as_).partner) {
    out.error = EdgeChamferError::bad_corner;
    return out;
  }
  if (t::at(b, t::at(b, a_t).partner).next != t::at(b, bt).partner) {
    out.error = EdgeChamferError::bad_corner;
    return out;
  }
  const t::EdgeId e_as = t::at(b, as_).edge;
  const t::EdgeId e_a_t = t::at(b, a_t).edge;
  const t::EdgeId e_bs = t::at(b, bs).edge;
  const t::EdgeId e_bt = t::at(b, bt).edge;
  const t::Edge x_as = t::at(b, e_as);
  const t::Edge x_a_t = t::at(b, e_a_t);
  const t::Edge x_bs = t::at(b, e_bs);
  const t::Edge x_bt = t::at(b, e_bt);
  const t::EdgeId ends[4] = {e_as, e_a_t, e_bs, e_bt};
  const t::Edge recs[4] = {x_as, x_a_t, x_bs, x_bt};
  for (int i = 0; i < 4; ++i) {
    if (ends[i] == edge || recs[i].curve.kind != t::CurveKind::line) {
      out.error = EdgeChamferError::bad_corner;
      return out;
    }
  }
  if (e_as == e_a_t || e_bs == e_bt || e_as == e_bs || e_a_t == e_bt) {
    out.error = EdgeChamferError::bad_corner;
    return out;
  }
  struct End {
    bool bad_corner = false;
    bool too_big = false;
    m::Point3 point{};
  };
  const auto setback = [&](t::EdgeId x, t::VertexId from, const m::Vec3& in_dir) -> End {
    End r;
    const t::Edge ex = t::at(b, x);
    const t::VertexId far = (ex.v0 == from) ? ex.v1 : ex.v0;
    const m::Point3 p0 = t::at(b, from).point;
    const m::Vec3 w = t::at(b, far).point - p0;
    const double wl = m::length(w);
    if (!(wl > tol)) {
      r.bad_corner = true;
      return r;
    }
    const m::Vec3 u = w * (1.0 / wl);
    const double sn = m::dot(u, in_dir);
    if (!(sn > 0.0)) {
      r.bad_corner = true;
      return r;
    }
    const double along = size / sn;
    if (!(wl - along > tol)) {
      r.too_big = true;
      return r;
    }
    r.point = p0 + u * along;
    return r;
  };
  const End r_as = setback(e_as, vs, in_a);
  const End r_a_t = setback(e_a_t, vt, in_a);
  const End r_bs = setback(e_bs, vs, in_b);
  const End r_bt = setback(e_bt, vt, in_b);
  if (r_as.bad_corner || r_a_t.bad_corner || r_bs.bad_corner || r_bt.bad_corner) {
    out.error = EdgeChamferError::bad_corner;
    return out;
  }
  if (r_as.too_big || r_a_t.too_big || r_bs.too_big || r_bt.too_big) {
    out.error = EdgeChamferError::too_big;
    return out;
  }
  const m::Point3 qa_s = r_as.point;
  const m::Point3 qa_t = r_a_t.point;
  const m::Point3 qb_s = r_bs.point;
  const m::Point3 qb_t = r_bt.point;
  const t::LoopId loop_b = c2.loop;
  (void) semv(b, e_bs, qb_s);
  (void) semv(b, e_bt, qb_t);
  const t::CoedgeId hs = t::at(b, c1.partner).next;
  const t::CoedgeId ht = t::at(b, c1.partner).prev;
  const t::CoedgeId a = t::at(b, ht).prev;
  const t::MefResult mf = *mef(b, loop_b, a, hs);
  const m::Vec3 n = *m::normalized(na + nb, 0.0);
  const cad::geom::Plane cham{qa_s, d, m::cross(n, d), n};
  const t::SurfaceRef sref = t::add_surface(b, cham);
  t::at(b, mf.face).surface = sref;
  t::at(b, mf.face).reversed = false;
  t::at(b, vs).point = qa_s;
  t::at(b, vt).point = qa_t;
  const auto reline = [&](t::EdgeId x) {
    const t::Edge ex = t::at(b, x);
    const m::Point3 p0 = t::at(b, ex.v0).point;
    const m::Point3 p1 = t::at(b, ex.v1).point;
    t::Edge& rx = t::at(b, x);
    rx.curve = t::add_curve(b, *cad::geom::line_through(p0, p1, 0.0));
    rx.t0 = 0.0;
    rx.t1 = m::length(p1 - p0);
  };
  t::CoedgeId cur = t::at(b, mf.loop).first;
  for (int i = 0; i < 4; ++i) {
    const t::Coedge ce = t::at(b, cur);
    reline(ce.edge);
    cur = ce.next;
  }
  reline(e_as);
  reline(e_a_t);
  reline(t::at(b, t::at(b, mf.n1).prev).edge);
  reline(t::at(b, t::at(b, mf.n1).next).edge);
  out.error = EdgeChamferError::none;
  out.chamfer = mf.face;
  out.face_a = fa;
  out.face_b = fb;
  out.edge = mf.edge;
  return out;
}

}  // namespace cad::ops
