// wedge_clear.hpp — does the wedge a straight-edge chamfer removes clear of every other face?
//
// What this is for. add_edge_chamfer (T-321) cuts a wedge off a straight edge between two plane
// faces: along the edge, the triangle between the edge and the two lines `size` from it in its two
// faces. It looks only at the edge's own corners. wedge_clear tests the rest of the body — a hole or
// a pocket near the edge, a tab standing next to it — the way ring_clear does for a round rim. For a
// block 100 x 60 x 20 with a hole of radius 3 in the top at (30, 6), chamfering the top's front
// edge: size 2.9 is clear; size 3 is blocked by the hole's wall.
//
// The wedge and its seven planes. The wedge is convex, and so is the set of points that stand for
// one face, so one plane with the wedge on one side and all of a face's points strictly on the other
// proves they do not meet. Seven planes are tried, and a face is clear when one of them works for
// all of its points: before the start of the edge, after its end, deeper than the chamfer's plane,
// outside the plane of face A, outside the plane of face B (the wedge's own five faces), and
// `size` from the edge in each of the two faces' directions. These are not every separating plane
// there is, so the test is conservative: it can refuse a chamfer that would have fitted, never pass
// one that cuts into a neighbour. Touching counts as in the way — every comparison is strict and tol
// widens the wedge — so a hole whose rim touches the setback line, or a wall standing on face A next
// to the edge, is blocked.
//
// Which points stand for a face. A plane face whose every edge is a line is the hull of its corners,
// so the points of its vertices stand for it and a slanted face next to the edge is judged exactly.
// Any other face — curved, or with an arc edge — lies inside the box of detail::face_box, so that
// box's eight corners stand for it. A face with no point to test (no coedge, an empty box) is
// skipped.
//
// The four faces not tested. fa and fb are the faces being cut. fs and ft are the faces at the two
// ends of the edge: they touch the wedge by construction and add_edge_chamfer trims them. What is
// cut into them near the corner (a hole in the end face) has faces of its own — walls and a floor —
// and those are tested.
//
// Cost: the faces of b and their edges, once each.
//
// Thread safety: reads b only; concurrent calls on the same const Body are safe.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <optional>, <vector>, cad/math/box3.hpp,
// cad/math/point3.hpp, cad/math/vec3.hpp, cad/ops/recess_check.hpp, cad/topo/body.hpp and
// cad/topo/geometry.hpp.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why wedge_clear stopped.
enum class WedgeClearError : std::uint8_t {
  none = 0,     // nothing is in the way
  bad_edge = 1, // not a live straight edge between two different plane faces
  bad_size = 2, // size or tol not finite and > 0
  blocked = 3,  // a face is in the way
};

// The outcome of wedge_clear: the reason it stopped and, for blocked, the face in the way.
struct WedgeClear {
  WedgeClearError error = WedgeClearError::none;
  cad::topo::FaceId face{};  // valid only for blocked
};

namespace detail {

// The points that stand for face f in the wedge test: the points of v0 and v1 of every edge, when f
// lies on a plane and every edge of every one of its loops is a line (that face is the hull of its
// corners), and otherwise the 8 corners of detail::face_box(b, f), which bounds the face. Empty when
// f has no coedge, or is not made of lines and its box is empty. A loop with no coedge is skipped.
inline std::vector<cad::math::Point3> wedge_points(const cad::topo::Body& b, cad::topo::FaceId f) {
  namespace t = cad::topo;
  namespace m = cad::math;
  std::vector<m::Point3> pts;
  bool corners = (t::at(b, f).surface.kind == t::SurfaceKind::plane);
  if (corners) {
    for (t::LoopId l = t::at(b, f).first_loop; l.valid() && corners; l = t::at(b, l).next) {
      const t::CoedgeId first = t::at(b, l).first;
      if (!first.valid()) {
        continue;
      }
      t::CoedgeId c = first;
      do {
        const t::Edge& ed = t::at(b, t::at(b, c).edge);
        if (ed.curve.kind != t::CurveKind::line) {
          corners = false;
          break;
        }
        pts.push_back(t::at(b, ed.v0).point);
        pts.push_back(t::at(b, ed.v1).point);
        c = t::at(b, c).next;
      } while (c.valid() && !(c == first));
    }
  }
  if (corners) {
    return pts;
  }
  pts.clear();
  const m::Box3 box = detail::face_box(b, f);
  if (m::is_empty(box)) {
    return pts;
  }
  pts.reserve(8);
  for (int i = 0; i < 8; ++i) {
    pts.push_back(m::Point3{(i & 1) ? box.hi.x : box.lo.x, (i & 2) ? box.hi.y : box.lo.y,
                            (i & 4) ? box.hi.z : box.lo.z});
  }
  return pts;
}

}  // namespace detail

// Does the wedge a chamfer of `size` on `edge` removes clear of every other face of b? See the file
// header for the wedge, the seven planes and which faces are judged.
// In: b, the body; edge, which must name a live edge whose curve is a line with two distinct
// vertices, used by two coedges whose loops lie on two different plane faces; size, the chamfer size
// in mm; tol, the caller's tolerance in mm — this function has no tolerance of its own and puts tol
// only against lengths.
// Out: none (face invalid) when every face but the four named in the file header is clear; blocked
// with face the first face in face index order that is not; bad_size when size or tol is not finite
// and > 0; bad_edge when the edge is not as above, when its two faces are the same face or do not
// lie on planes in range, when the edge has no length past tol, or when na + nb gives no direction
// (two faces whose outward normals cancel, or a non-finite normal).
// Order of the checks: the edge's shape, then size and tol. A face with no point to test is skipped.
// Touching counts as in the way. Reads b only.
inline WedgeClear wedge_clear(const cad::topo::Body& b, cad::topo::EdgeId edge, double size,
                              double tol) {
  namespace t = cad::topo;
  namespace m = cad::math;
  const WedgeClear bad_edge{WedgeClearError::bad_edge, t::FaceId{}};
  if (!t::in_range(b, edge)) {
    return bad_edge;
  }
  const t::Edge& ee = t::at(b, edge);
  if (!ee.alive || ee.v0 == ee.v1 || ee.curve.kind != t::CurveKind::line) {
    return bad_edge;
  }
  if (!std::isfinite(tol) || !(tol > 0.0) || !std::isfinite(size) || !(size > 0.0)) {
    return {WedgeClearError::bad_size, t::FaceId{}};
  }
  const t::CoedgeId c1 = ee.coedge;
  if (!t::in_range(b, c1)) {
    return bad_edge;
  }
  const t::Coedge& co1 = t::at(b, c1);
  const t::CoedgeId c2 = co1.partner;
  if (!t::in_range(b, c2) || !t::in_range(b, co1.loop)) {
    return bad_edge;
  }
  const t::Coedge& co2 = t::at(b, c2);
  if (!t::in_range(b, co2.loop)) {
    return bad_edge;
  }
  const t::FaceId fa = t::at(b, co1.loop).face;
  const t::FaceId fb = t::at(b, co2.loop).face;
  if (!t::in_range(b, fa) || !t::in_range(b, fb) || fa == fb) {
    return bad_edge;
  }
  const t::Face& face_a = t::at(b, fa);
  const t::Face& face_b = t::at(b, fb);
  if (face_a.surface.kind != t::SurfaceKind::plane || face_b.surface.kind != t::SurfaceKind::plane) {
    return bad_edge;
  }
  if (!t::in_range(b, face_a.surface) || !t::in_range(b, face_b.surface)) {
    return bad_edge;
  }
  const m::Vec3 raw_a = b.planes[face_a.surface.index].normal;
  const m::Vec3 raw_b = b.planes[face_b.surface.index].normal;
  const m::Vec3 na = face_a.reversed ? -raw_a : raw_a;
  const m::Vec3 nb = face_b.reversed ? -raw_b : raw_b;
  const t::VertexId vs = t::start(b, c1);
  const t::VertexId vt = t::end(b, c1);
  if (!t::in_range(b, vs) || !t::in_range(b, vt)) {
    return bad_edge;
  }
  const m::Point3 ps = t::at(b, vs).point;
  const m::Point3 pt = t::at(b, vt).point;
  const m::Vec3 delta = pt - ps;
  const double len = m::length(delta);
  if (!(len > tol)) {
    return bad_edge;
  }
  const m::Vec3 d = delta * (1.0 / len);
  const std::optional<m::Vec3> nc = m::normalized(na + nb, 0.0);
  if (!nc.has_value()) {
    return bad_edge;
  }
  const m::Vec3 in_a = m::cross(na, d);
  const m::Vec3 in_b = m::cross(d, nb);
  const double h = size * std::fabs(m::dot(in_a, *nc));
  // The face on the other side of the coedge after (before) c1 in its loop: the face at the end
  // (start) of the edge.
  const auto across = [&](t::CoedgeId c) -> t::FaceId {
    if (!t::in_range(b, c)) {
      return t::FaceId{};
    }
    const t::CoedgeId p = t::at(b, c).partner;
    if (!t::in_range(b, p) || !t::in_range(b, t::at(b, p).loop)) {
      return t::FaceId{};
    }
    return t::at(b, t::at(b, p).loop).face;
  };
  const t::FaceId fs = across(co1.prev);
  const t::FaceId ft = across(co1.next);
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    const t::FaceId g = t::make_handle<t::FaceTag>(i);
    if (!b.faces[i].alive || g == fa || g == fb || g == fs || g == ft) {
      continue;
    }
    const std::vector<m::Point3> pts = detail::wedge_points(b, g);
    if (pts.empty()) {
      continue;
    }
    std::array<bool, 7> side{true, true, true, true, true, true, true};
    for (const m::Point3& q : pts) {
      const m::Vec3 w = q - ps;
      const double s = m::dot(w, d);
      side[0] = side[0] && (s < -tol);
      side[1] = side[1] && (s > len + tol);
      side[2] = side[2] && (m::dot(w, *nc) < -h - tol);
      side[3] = side[3] && (m::dot(w, na) > tol);
      side[4] = side[4] && (m::dot(w, nb) > tol);
      side[5] = side[5] && (m::dot(w, in_a) > size + tol);
      side[6] = side[6] && (m::dot(w, in_b) > size + tol);
    }
    bool clear = false;
    for (bool one : side) {
      clear = clear || one;
    }
    if (!clear) {
      return {WedgeClearError::blocked, g};
    }
  }
  return {WedgeClearError::none, t::FaceId{}};
}

}  // namespace cad::ops
