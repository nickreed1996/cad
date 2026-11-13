// recess_check.hpp — check_recess: may a recess be cut into this planar face at this ring?
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/geom/bounds.hpp"
#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why a recess may not be cut. none when it may. index says where (see each).
enum class PlacementError : std::uint8_t {
  none,
  bad_face,       // face not in range or not alive
  not_planar,     // its surface is not a plane in range
  reversed_face,  // the face is reversed
  bad_tolerance,  // tol not finite and > 0
  bad_depth,      // depth not finite and > 0
  bad_ring,       // no edges, or one edge that is not an arc
  small_edge,     // index = k: line k not longer than tol, or arc k's radius not larger than tol
  crosses_edge,   // index = an edge of the face whose box meets the ring's padded box
  outside_face,   // index = a loop of the face: the ring is outside its outer loop or inside a hole
  too_close,      // index = another live face whose box meets the recess box
};

// The result of check_recess: the reason a recess may not be cut, and where.
struct PlacementCheck {
  PlacementError error = PlacementError::none;
  std::uint32_t index = 0;  // 0 unless the error above says otherwise
};

namespace detail {

// The box of edge e in plane p's (u, v).
inline cad::geom::Box2 edge_box_uv(const cad::topo::Body& b, const cad::geom::Plane& p,
                                   cad::topo::EdgeId e) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  const t::Edge& ed = t::at(b, e);
  if (ed.curve.kind == t::CurveKind::circle && t::in_range(b, ed.curve)) {
    const g::Circle& c = b.circles[ed.curve.index];
    const std::array<double, 2> m = g::project(p, c.frame.origin);
    const double r = c.radius;
    return {cad::math::Point2{m[0] - r, m[1] - r}, cad::math::Point2{m[0] + r, m[1] + r}};
  }
  const std::array<double, 2> a = g::project(p, t::at(b, ed.v0).point);
  const std::array<double, 2> z = g::project(p, t::at(b, ed.v1).point);
  return {cad::math::Point2{a[0] < z[0] ? a[0] : z[0], a[1] < z[1] ? a[1] : z[1]},
          cad::math::Point2{a[0] > z[0] ? a[0] : z[0], a[1] > z[1] ? a[1] : z[1]}};
}

// The loop's polygon in plane p's (u, v): the (u, v) of each coedge's start.
inline std::vector<cad::math::Point2> loop_polygon(const cad::topo::Body& b,
                                                  const cad::geom::Plane& p, cad::topo::LoopId l) {
  namespace t = cad::topo;
  std::vector<cad::math::Point2> poly;
  const t::CoedgeId first = t::at(b, l).first;
  if (!first.valid()) {
    return poly;
  }
  t::CoedgeId c = first;
  do {
    const std::array<double, 2> uv = cad::geom::project(p, t::at(b, t::start(b, c)).point);
    poly.push_back(cad::math::Point2{uv[0], uv[1]});
    c = t::at(b, c).next;
  } while (c.valid() && !(c == first));
  return poly;
}

// The 3D box of face f, from its edges' curves and vertices.
inline cad::math::Box3 face_box(const cad::topo::Body& b, cad::topo::FaceId f) {
  namespace t = cad::topo;
  cad::math::Box3 out = cad::math::empty_box();
  for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId first = t::at(b, l).first;
    if (!first.valid()) {
      continue;
    }
    t::CoedgeId c = first;
    do {
      const t::Edge& ed = t::at(b, t::at(b, c).edge);
      if (ed.curve.kind == t::CurveKind::circle && t::in_range(b, ed.curve)) {
        out = cad::math::merged(out, cad::geom::box(b.circles[ed.curve.index]));
      } else {
        out = cad::math::expanded(out, t::at(b, ed.v0).point);
        out = cad::math::expanded(out, t::at(b, ed.v1).point);
      }
      c = t::at(b, c).next;
    } while (c.valid() && !(c == first));
  }
  return out;
}

// Closed 2D boxes meet.
inline bool overlap2(const cad::geom::Box2& a, const cad::geom::Box2& c) {
  return a.lo.x <= c.hi.x && c.lo.x <= a.hi.x && a.lo.y <= c.hi.y && c.lo.y <= a.hi.y;
}

}  // namespace detail

// May ring be cut depth deep into face of b, with tolerance tol?
inline PlacementCheck check_recess(const cad::topo::Body& b, cad::topo::FaceId face,
                                   const cad::geom::Ring& ring, double depth, double tol) {
  namespace t = cad::topo;
  namespace g = cad::geom;
  PlacementCheck out;

  // 1. The same checks add_recess makes, then tol, depth and the ring.
  if (!t::in_range(b, face) || !t::at(b, face).alive) {
    out.error = PlacementError::bad_face;
    return out;
  }
  const t::SurfaceRef surf = t::at(b, face).surface;
  if (surf.kind != t::SurfaceKind::plane || !t::in_range(b, surf)) {
    out.error = PlacementError::not_planar;
    return out;
  }
  if (t::at(b, face).reversed) {
    out.error = PlacementError::reversed_face;
    return out;
  }
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    out.error = PlacementError::bad_tolerance;
    return out;
  }
  if (!std::isfinite(depth) || !(depth > 0.0)) {
    out.error = PlacementError::bad_depth;
    return out;
  }
  const std::size_t m = ring.edges.size();
  if (m == 0 || (m == 1 && !ring.edges[0].arc)) {
    out.error = PlacementError::bad_ring;
    return out;
  }

  // 2. Condition 1: no edge of the ring is tiny.
  for (std::size_t k = 0; k < m; ++k) {
    const double s = ring.edges[k].arc
                         ? ring.edges[k].radius
                         : cad::math::length(ring.edges[(k + 1) % m].start - ring.edges[k].start);
    if (!(s > tol)) {
      out.error = PlacementError::small_edge;
      out.index = static_cast<std::uint32_t>(k);
      return out;
    }
  }

  // 3. The ring's box, padded by tol.
  const g::Plane P = b.planes[surf.index];
  const g::Box2 rb = g::ring_box(ring);
  const g::Box2 rp{cad::math::Point2{rb.lo.x - tol, rb.lo.y - tol},
                   cad::math::Point2{rb.hi.x + tol, rb.hi.y + tol}};

  // 4. Condition 2a: the padded ring box meets no edge of the face.
  for (t::LoopId l = t::at(b, face).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId first = t::at(b, l).first;
    if (!first.valid()) {
      continue;
    }
    t::CoedgeId c = first;
    do {
      const t::EdgeId e = t::at(b, c).edge;
      if (detail::overlap2(detail::edge_box_uv(b, P, e), rp)) {
        out.error = PlacementError::crosses_edge;
        out.index = e.index;
        return out;
      }
      c = t::at(b, c).next;
    } while (c.valid() && !(c == first));
  }

  // 5. Condition 2b: the ring's first point is inside the outer loop and in no hole.
  const cad::math::Point2 q = ring.edges[0].start;
  bool outer = true;
  for (t::LoopId l = t::at(b, face).first_loop; l.valid(); l = t::at(b, l).next) {
    const cad::math::Containment c =
        cad::math::point_in_polygon(detail::loop_polygon(b, P, l), q);
    const bool want = outer ? c == cad::math::Containment::inside
                            : c == cad::math::Containment::outside;
    if (!want) {
      out.error = PlacementError::outside_face;
      out.index = l.index;
      return out;
    }
    outer = false;
  }

  // 6. Condition 3: no other live face is near the volume the recess removes.
  const g::Vec3 up = P.normal * tol;
  const g::Vec3 down = P.normal * (-(depth + tol));
  cad::math::Box3 vol = cad::math::empty_box();
  const double us[2] = {rp.lo.x, rp.hi.x};
  const double vs[2] = {rp.lo.y, rp.hi.y};
  for (const double u : us) {
    for (const double v : vs) {
      vol = cad::math::expanded(vol, g::point_at(P, u, v) + up);
      vol = cad::math::expanded(vol, g::point_at(P, u, v) + down);
    }
  }
  for (std::size_t gi = 0; gi < b.faces.size(); ++gi) {
    if (gi == static_cast<std::size_t>(face.index)) {
      continue;
    }
    const t::FaceId other = t::make_handle<t::FaceTag>(gi);
    if (!t::at(b, other).alive) {
      continue;
    }
    if (cad::math::overlaps(detail::face_box(b, other), vol)) {
      out.error = PlacementError::too_close;
      out.index = static_cast<std::uint32_t>(gi);
      return out;
    }
  }

  // 7. Every condition holds.
  return out;
}

}  // namespace cad::ops
