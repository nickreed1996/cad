// corners.hpp — internal_corners: the vertical inside corners of a body that a milling tool has to
// fit into (SPEC.md §5.4, docs/algorithms/checks.md check 1).
//
// What an inside corner is. Where the boundary turns towards the material along a direction parallel
// to the setup's access axis, a round end mill cannot cut the sharp turn: a square corner leaves a
// square notch, and a rounded one can only be cut with a tool no wider than it. SPEC §5.4 states the
// rule as "internal corner radius >= smallest tool radius that can reach it"; this file finds the
// corners and measures them, and a later task applies the tool table and names the results.
//
// The two kinds, both found by walking the boundary rather than by measuring geometry:
// - a concave cylinder face whose axis runs along the access direction: a rounded pocket corner
//   (SPEC §0's cable_slot.corner[+X+Y], radius 3). It is concave when the face is reversed, since a
//   face's outward normal is the cylinder's radial normal negated by `reversed` and material then lies
//   outside the cylinder. radius is the cylinder's, depth is the face's extent along access.
// - a concave straight edge along the access direction between two planar faces: a square pocket
//   corner, where cable_slot.wall[-Y] meets cable_slot.wall[+X]. radius is 0, depth is the edge's
//   extent along access.
// A face or edge whose direction is not along access is skipped: it is not a corner a tool reaching
// along access has to fit into.
//
// Holes are excluded. A cylinder face whose loop contains a closed edge (v0 == v1, a full circle) runs
// all the way round the axis: that is a bore, and a bore is drilled rather than milled, so it is not
// an internal corner. A milled corner spans well under a full turn and has no such edge.
//
// The concavity test for an edge is local: it looks only at the edge and its two neighbouring faces.
// n1 and n2 are those faces' outward normals, d1 the direction the edge's coedge runs in, d2 = -d1,
// t2 = cross(n2, d2) — the direction F2 leaves the edge, seen from outside its own face — and
// sine = dot(t2, n1) / |d2|. sine > kConcaveSine means F2 leaves the edge on the outer side of F1,
// which is the concave turn; flat and convex give sine at or below the limit. A test on whole faces
// cannot replace it: a planar face that wraps round a pocket (the milled top) is concave along part of
// its boundary and convex along the rest, so it has no per-face answer to give.
//
// Two freedoms the test does not depend on. An edge records only one of its two coedges: taking the
// other one swaps F1 with F2 and d1 with d2, and the triple product det(n1, n2, d1) that sine comes
// from is unchanged, so the verdict is the same either way. Nor does it matter how a plane stores its
// normal: the test uses the outward normal (plane.normal negated when the face is reversed), so a face
// that stores the inward normal and sets `reversed` is treated exactly like one storing the outward.
//
// Order and reproducibility (docs/decisions/D-004): faces come first in face index order, then edges
// in edge index order; nothing is sorted by address or hashed, and the same body gives the same vector
// in every build. Only the face and edge arrays are scanned, so the cost is O(F + E), plus one walk of
// the loops of each face tested as a cylinder corner.
//
// Thread safety: reads b and writes nothing to it, so concurrent calls sharing one body are safe.
//
// Only <cmath>, <cstdint> and <vector>, cad/geom/cylinder.hpp, cad/geom/line.hpp,
// cad/geom/plane.hpp, cad/math/point3.hpp, cad/math/vec3.hpp and cad/topo/body.hpp.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::check {

// The sine below which two planar faces meeting at an edge are not a concave corner: there they are
// flat or convex, and no tool has trouble reaching them.
inline constexpr double kConcaveSine = 1e-9;

// One inside corner of a body. `edge` false: `index` is a face, a concave cylinder along the access
// axis, and `radius` is that cylinder's radius in mm. `edge` true: `index` is an edge, a concave
// straight line along the access axis between two planar faces, and `radius` is 0. `depth` is the
// corner's extent along the access axis, in mm.
struct Corner {
  bool edge = false;
  std::uint32_t index = 0;
  double radius = 0.0;
  double depth = 0.0;
};

namespace detail {

// Calls fn(point) for the start vertex of every coedge of every loop of face f: loops from
// first_loop along next while valid(), and in each loop coedges from loop.first along next until back
// at first. A loop whose first is not valid is skipped, as is a face index beyond the face array. The
// start of a coedge is its edge's v0, or v1 when the coedge is reversed. fn is called in walk order
// and takes a cad::math::Point3. Reads only.
template <typename F>
inline void for_face_vertices(const cad::topo::Body& b, std::uint32_t f, F&& fn) {
  if (f >= b.faces.size()) return;
  cad::topo::LoopId lo = b.faces[f].first_loop;
  while (lo.valid() && lo.index < b.loops.size()) {
    const cad::topo::Loop& loop = b.loops[lo.index];
    const cad::topo::CoedgeId first = loop.first;
    if (first.valid() && first.index < b.coedges.size()) {
      cad::topo::CoedgeId c = first;
      while (c.index < b.coedges.size()) {
        const cad::topo::Coedge& co = b.coedges[c.index];
        if (co.edge.valid() && co.edge.index < b.edges.size()) {
          const cad::topo::Edge& ed = b.edges[co.edge.index];
          const std::uint32_t vi = co.reversed ? ed.v1.index : ed.v0.index;
          if (vi < b.vertices.size()) fn(b.vertices[vi].point);
        }
        const cad::topo::CoedgeId nx = co.next;
        if (!nx.valid() || nx.index == first.index) break;
        c = nx;
      }
    }
    lo = loop.next;
  }
}

// The extent of face f along the direction a: max - min of dot(p, a) over the points
// for_face_vertices visits for f, in the length unit of the body. 0 when it visits no point, and
// never negative. Reads only.
inline double extent_along(const cad::topo::Body& b, std::uint32_t f, cad::math::Vec3 a) {
  bool any = false;
  double lo = 0.0;
  double hi = 0.0;
  detail::for_face_vertices(b, f, [&](cad::math::Point3 p) {
    const double t = cad::math::dot(p - cad::math::Point3{0.0, 0.0, 0.0}, a);
    if (!any) {
      lo = t;
      hi = t;
      any = true;
      return;
    }
    if (t < lo) lo = t;
    if (t > hi) hi = t;
  });
  return any ? (hi - lo) : 0.0;
}

// True when some edge of some loop of face f (the same walk as for_face_vertices) is closed — its v0
// and v1 are the same vertex — so the face runs all the way round its axis and is a hole's bore rather
// than a corner. Stops at the first closed edge; false for a face index beyond the face array.
inline bool has_closed_edge(const cad::topo::Body& b, std::uint32_t f) {
  if (f >= b.faces.size()) return false;
  cad::topo::LoopId lo = b.faces[f].first_loop;
  while (lo.valid() && lo.index < b.loops.size()) {
    const cad::topo::Loop& loop = b.loops[lo.index];
    const cad::topo::CoedgeId first = loop.first;
    if (first.valid() && first.index < b.coedges.size()) {
      cad::topo::CoedgeId c = first;
      while (c.index < b.coedges.size()) {
        const cad::topo::Coedge& co = b.coedges[c.index];
        if (co.edge.valid() && co.edge.index < b.edges.size() &&
            b.edges[co.edge.index].v0.index == b.edges[co.edge.index].v1.index) {
          return true;
        }
        const cad::topo::CoedgeId nx = co.next;
        if (!nx.valid() || nx.index == first.index) break;
        c = nx;
      }
    }
    lo = loop.next;
  }
  return false;
}

// True when the unit direction d is along the unit direction a, either sense:
// |dot(d, a)| >= 1.0 - 1e-9. Both are taken as given, so a vector that is not unit length only passes
// when its dot with the other is that close to 1.
inline bool along(cad::math::Vec3 d, cad::math::Vec3 a) {
  return std::fabs(cad::math::dot(d, a)) >= 1.0 - 1e-9;
}

}  // namespace detail

// The inside corners of body b along `access`, a unit vector such as a setup's access axis.
// Faces come first, in face index order: face f is a corner when it is alive, its surface is a
// cylinder, f.reversed (the material is outside the cylinder, so the turn is concave),
// along(cylinder.frame.normal, access) and !has_closed_edge(b, f) — then
// Corner{false, f, cylinder.radius, extent_along(b, f, access)}.
// Edges follow, in edge index order: edge e is a corner when it is alive, its curve is a line with
// along(line.dir, access), and — with c the edge's coedge, p its partner, F1 c's loop's face and F2
// p's loop's face — F1 != F2, both planar, and the edge is concave: n1 and n2 are the two faces'
// outward normals (plane.normal, negated when the face is reversed), d1 is the direction c runs
// (v1 - v0 of the edge's points, or v0 - v1 when c.reversed), d2 = -d1, t2 = cross(n2, d2), and
// sine = dot(t2, n1) / |d2| must exceed kConcaveSine. An edge whose |d2| is not > 0 is skipped, and so
// is one whose two coedges, loops or faces are missing — then nothing here reads past the body.
// Each such edge gives Corner{true, e, 0.0, |dot(v1 - v0, access)|}.
// A body with no such face or edge gives an empty vector. Reads only; the order is fixed by the
// indices, not by the allocator (docs/decisions/D-004).
inline std::vector<Corner> internal_corners(const cad::topo::Body& b, cad::math::Vec3 access) {
  std::vector<Corner> out;
  // Concave cylinder faces whose axis is along access and that are not a hole's bore.
  for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(b.faces.size()); ++f) {
    const cad::topo::Face& face = b.faces[f];
    if (!face.alive) continue;
    if (face.surface.kind != cad::topo::SurfaceKind::cylinder) continue;
    if (!face.reversed) continue;
    if (face.surface.index >= b.cylinders.size()) continue;
    const cad::geom::Cylinder& cyl = b.cylinders[face.surface.index];
    if (!detail::along(cyl.frame.normal, access)) continue;
    if (detail::has_closed_edge(b, f)) continue;
    out.push_back(Corner{false, f, cyl.radius, detail::extent_along(b, f, access)});
  }
  // Concave straight edges along access between two planar faces.
  for (std::uint32_t e = 0; e < static_cast<std::uint32_t>(b.edges.size()); ++e) {
    const cad::topo::Edge& edge = b.edges[e];
    if (!edge.alive) continue;
    if (edge.curve.kind != cad::topo::CurveKind::line) continue;
    if (edge.curve.index >= b.lines.size()) continue;
    if (!detail::along(b.lines[edge.curve.index].dir, access)) continue;
    if (!edge.coedge.valid() || edge.coedge.index >= b.coedges.size()) continue;
    const cad::topo::Coedge& c = b.coedges[edge.coedge.index];
    if (!c.partner.valid() || c.partner.index >= b.coedges.size()) continue;
    const cad::topo::Coedge& pc = b.coedges[c.partner.index];
    if (!c.loop.valid() || c.loop.index >= b.loops.size()) continue;
    if (!pc.loop.valid() || pc.loop.index >= b.loops.size()) continue;
    const cad::topo::FaceId f1 = b.loops[c.loop.index].face;
    const cad::topo::FaceId f2 = b.loops[pc.loop.index].face;
    if (!f1.valid() || !f2.valid() || f1.index >= b.faces.size() || f2.index >= b.faces.size()) {
      continue;
    }
    if (f1 == f2) continue;
    const cad::topo::Face& face1 = b.faces[f1.index];
    const cad::topo::Face& face2 = b.faces[f2.index];
    if (face1.surface.kind != cad::topo::SurfaceKind::plane) continue;
    if (face2.surface.kind != cad::topo::SurfaceKind::plane) continue;
    if (face1.surface.index >= b.planes.size()) continue;
    if (face2.surface.index >= b.planes.size()) continue;
    if (!edge.v0.valid() || !edge.v1.valid()) continue;
    if (edge.v0.index >= b.vertices.size() || edge.v1.index >= b.vertices.size()) continue;
    const cad::math::Vec3 n1 = face1.reversed ? -b.planes[face1.surface.index].normal
                                              : b.planes[face1.surface.index].normal;
    const cad::math::Vec3 n2 = face2.reversed ? -b.planes[face2.surface.index].normal
                                              : b.planes[face2.surface.index].normal;
    const cad::math::Point3 q0 = b.vertices[edge.v0.index].point;
    const cad::math::Point3 q1 = b.vertices[edge.v1.index].point;
    const cad::math::Vec3 d1 = c.reversed ? (q0 - q1) : (q1 - q0);
    const cad::math::Vec3 d2 = -d1;
    const double len2 = cad::math::length(d2);
    if (!(len2 > 0.0)) continue;
    const cad::math::Vec3 t2 = cad::math::cross(n2, d2);
    const double sine = cad::math::dot(t2, n1) / len2;
    if (!(sine > kConcaveSine)) continue;
    out.push_back(Corner{true, e, 0.0, std::fabs(cad::math::dot(q1 - q0, access))});
  }
  return out;
}

}  // namespace cad::check
