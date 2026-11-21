// dxf_face.hpp — the 2D profile of one planar face of a built body, for DXF export
// (docs/algorithms/dxf.md, "Which faces", "2D coordinates", "Entities, in order"). T-191 writes the
// file from the entities this produces.
//
// Why a face outline: there are no sketches before M7, and a named planar face is the 2D profile of a
// milled or cut part. Its name keeps the export stable.
//
// Which faces: planes whose normal is along X, Y or Z, tested exactly. The kernel builds planes from
// axis directions, so those normals are exact; a slanted face has no natural 2D frame in phase 1.
//
// Drawing axes. For the axis k of the plane's normal the drawing coordinates are the other two
// coordinates in cyclic order: k = Z gives (x, y), k = X gives (y, z), k = Y gives (z, x). Each pair
// is right-handed, and it is the same whichever way the face faces, so a part's profiles overlay. The
// part's own coordinates are used, with no offset.
//
// Arcs. A DXF arc is counter-clockwise, so an arc runs from the edge's own v0 to its own v1 when the
// circle's normal has a positive component along k, and the other way round when it is negative. The
// vertices make every arc end exactly where the next line starts.
//
// Determinism (D-004): the lines and the projection use only + - * / and std::fabs, so they are
// bit-identical across builds; an arc's angles use std::atan2, which may differ by one ulp across C
// libraries. Cost is linear in the face's coedges. Pure function reading the body only: safe to call
// from several threads.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "cad/io/dxf.hpp"
#include "cad/topo/body.hpp"

namespace cad::io {

// Why a face has no profile: none; surface — not a plane whose normal is along X, Y or Z; curve — an
// edge of the face is not on a line or a circle.
enum class DxfFaceError : std::uint8_t { none, surface, curve };

// The profile of one face. axis: 0 = X, 1 = Y, 2 = Z, the axis k of the plane's normal; level: the
// plane origin's coordinate along k; entities: the boundary, in order. On an error, entities is empty
// (axis and level are what they were when the error was found: 2 and 0.0 for a surface error).
struct DxfFace {
  DxfFaceError error = DxfFaceError::none;
  int axis = 2;
  double level = 0.0;
  std::vector<DxfEntity> entities;
};

namespace detail {

// Coordinate k of p (0 -> x, 1 -> y, 2 -> z), for Point3 and for Vec3.
inline double axis_coord(const cad::math::Point3& p, int k) {
  if (k == 0) return p.x;
  if (k == 1) return p.y;
  return p.z;
}
inline double axis_coord(const cad::math::Vec3& v, int k) {
  if (k == 0) return v.x;
  if (k == 1) return v.y;
  return v.z;
}

// The 2D point of p: a = axis_coord(p, (k + 1) % 3), b = axis_coord(p, (k + 2) % 3). So k = 2 gives
// (x, y), k = 0 gives (y, z), k = 1 gives (z, x).
inline void project(const cad::math::Point3& p, int k, double& a, double& b) {
  a = axis_coord(p, (k + 1) % 3);
  b = axis_coord(p, (k + 2) % 3);
}

// The angle of 2D point (pa, pb) around centre (ca, cb) in degrees in [0, 360):
// d = std::atan2(pb - cb, pa - ca) * (180.0 / std::numbers::pi); if d < 0.0, d += 360.0.
inline double angle_deg(double pa, double pb, double ca, double cb) {
  double d = std::atan2(pb - cb, pa - ca) * (180.0 / std::numbers::pi);
  if (d < 0.0) d += 360.0;
  return d;
}

}  // namespace detail

// The profile of face `face` of `body`. Precondition: face < body.faces.size(). The face's surface
// must be a plane whose normal has exactly one nonzero coordinate, and every edge of every loop of the
// face must lie on a line or a circle; anything else gives error surface or error curve with no
// entities. Loops are taken in the face's own order, and within a loop in the coedges' order, so the
// entities are in order; a loop with no coedges (an isolated vertex) contributes none. A line goes
// from the coedge's start to its end; a full circle edge (v0 == v1) is a circle, any other circle edge
// an arc from the edge's own v0 or v1 according to the sign of the circle normal along k. Reads body
// only; pure.
inline DxfFace dxf_face(const cad::topo::Body& body, std::size_t face) {
  DxfFace out;
  const cad::topo::Face& f = body.faces[face];
  if (f.surface.kind != cad::topo::SurfaceKind::plane) {
    out.error = DxfFaceError::surface;
    return out;
  }
  const cad::geom::Plane& P = body.planes[f.surface.index];

  int k = -1;
  int count = 0;
  for (int i = 0; i < 3; ++i) {
    const double c = detail::axis_coord(P.normal, i);
    if (!(std::fabs(c) <= 0.0)) {
      ++count;
      k = i;
    }
  }
  if (count != 1) {
    out.error = DxfFaceError::surface;
    return out;
  }
  out.axis = k;
  out.level = detail::axis_coord(P.origin, k);

  for (cad::topo::LoopId l = f.first_loop; l.valid(); l = body.loops[l.index].next) {
    const cad::topo::Loop& loop = body.loops[l.index];
    if (!loop.first.valid()) continue;
    const cad::topo::CoedgeId first = loop.first;
    cad::topo::CoedgeId c = first;
    for (;;) {
      const cad::topo::Coedge& co = body.coedges[c.index];
      const cad::topo::Edge& e = body.edges[co.edge.index];
      DxfEntity ent;
      if (e.curve.kind == cad::topo::CurveKind::line) {
        const cad::math::Point3& p0 =
            body.vertices[cad::topo::start(body, c).index].point;
        const cad::math::Point3& p1 = body.vertices[cad::topo::end(body, c).index].point;
        ent.kind = DxfKind::line;
        detail::project(p0, k, ent.x0, ent.y0);
        detail::project(p1, k, ent.x1, ent.y1);
      } else if (e.curve.kind == cad::topo::CurveKind::circle) {
        const cad::geom::Circle& C = body.circles[e.curve.index];
        ent.radius = C.radius;
        detail::project(C.frame.origin, k, ent.x0, ent.y0);
        if (e.v0.index == e.v1.index) {
          ent.kind = DxfKind::circle;
        } else {
          const double s0 = detail::angle_deg(
              detail::axis_coord(body.vertices[e.v0.index].point, (k + 1) % 3),
              detail::axis_coord(body.vertices[e.v0.index].point, (k + 2) % 3), ent.x0, ent.y0);
          const double s1 = detail::angle_deg(
              detail::axis_coord(body.vertices[e.v1.index].point, (k + 1) % 3),
              detail::axis_coord(body.vertices[e.v1.index].point, (k + 2) % 3), ent.x0, ent.y0);
          ent.kind = DxfKind::arc;
          if (detail::axis_coord(C.frame.normal, k) > 0.0) {
            ent.start_deg = s0;
            ent.end_deg = s1;
          } else {
            ent.start_deg = s1;
            ent.end_deg = s0;
          }
        }
      } else {
        out.error = DxfFaceError::curve;
        out.entities.clear();
        return out;
      }
      out.entities.push_back(ent);
      if (!co.next.valid() || co.next.index == first.index) break;
      c = co.next;
    }
  }
  return out;
}

}  // namespace cad::io
