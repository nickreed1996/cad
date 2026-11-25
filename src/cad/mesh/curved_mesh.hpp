// curved_mesh.hpp — the triangle mesh of a body whose faces are planes (with lines and arcs in their
// loops), the cylinder walls a recess or a round solid makes or the cone walls a taper or a chamfer
// makes (T-131, T-137, T-138, T-287, D-022): the step between the B-rep and STL export for a body
// that is not a polyhedron (SPEC §13 M5, the §0 bracket).
//
// What this is for. Display, STL/3MF export, and a mesh volume that checks a build — the same solid
// measured through the mesh's triangles, including the curved walls a polyhedron never had.
//
// How it extends mesh_polyhedron (cad/mesh/body_mesh.hpp). Points are the live vertices in index
// order first, exactly as there, so a body whose faces are planes and whose edges are all lines gives
// exactly the same points and the same triangles, and anything that already reads that mesh — a point
// index per vertex, tri_face per triangle — reads this one the same way.
//
// Why each edge's interior samples come after the vertices. sample_edges (cad/mesh/edge_samples.hpp)
// is asked once for the whole body, so an edge's points exist once and both faces that use it take
// their boundary from the same list: the two sides of a curved edge get the very same points and the
// mesh is closed. first_interior[e] is where edge e's interior samples began, so a coedge finds its
// points with two array reads; a line or a dead edge contributes none, leaving one point per vertex.
//
// Planar faces are meshed as before, on a ring that now follows sampled arcs. Each loop's ring is its
// coedges' points in order (detail::coedge_points), projected with cad::geom::project onto the face's
// plane — (u, v), or (u, -v) for a reversed face, for the same reason body_mesh.hpp gives — then
// bridge_holes and ear_clip, the first loop the outer ring and each further one a hole, and each
// TriIndex maps back through the ring to a point index. With straight edges only the ring is the
// vertices again, so the triangles are the ones mesh_polyhedron gave.
//
// The cylinder and cone strip and its precondition. A cylinder face is meshed when it is the wall
// add_recess makes. A cone face is meshed when it is a frustum wall: the cone between two circles of
// different radius at two heights, the side a taper or a chamfer on a turned part leaves. Both need
// one loop of exactly 4 coedges that alternate not-line, line, not-line, line — the two arcs at two
// heights and the two straight lines between them, for a cone wall one seam generator used twice —
// and with A and C the two arcs' point lists, A.size() == C.size(). That equality holds because the
// two circles of one wall are sampled at the same angles — a full turn is cut into per_turn points
// whatever its radius — and so at the same count, and the two chains run opposite ways around the
// loop; the strip therefore pairs a_i with c_(n-i). The two line coedges supply the two points that
// close each arc chain at its far end.
//
// Why the same strip is right for a cone wall. Past the loop shape the strip reads only the two arcs'
// sample points, and those of a cone wall of that shape say what a strip needs: a_i and c_(n-i) are at
// the same angle of the two circles, so they are the two ends of one straight generator of the cone,
// and every quad between two neighbouring generators has its four corners on the cone and is flat
// enough to split either way.
//
// Why the strip triangles keep the loop's orientation. Each of the two triangles of step i takes one
// of the loop's own boundary edges in the direction the loop runs — {A[i], A[i + 1], ...} uses the arc
// edge A[i] to A[i + 1], {A[i], ..., C[n - i]} the arc edge C[n - 1 - i] to C[n - i], both increasing
// along a chain that was built in the coedge's direction — the way ear_clip keeps a planar ring's
// boundary edges, so the wall faces the same side as the loop's face does. The third edge of each
// triangle (a rung) is the third edge of the neighbour's triangle in the opposite direction: rung
// A[i + 1] to C[n - 1 - i] of the first is C[n - 1 - i] to A[i + 1] of the second at step i + 1, so
// only the loop's boundary edges are left over, and the boundary of the strip is the wall's four edges.
//
// What is refused, and why. A face that is not a plane and not a cylinder or cone face of that shape
// — a sphere or torus face, a cylinder or cone wall with another loop or another edge pattern, the
// two arcs sampled at different counts — is reported as unsupported_face, as is a planar face whose
// loops bridge_holes joins into nothing or whose bridged ring ear_clip cannot triangulate. Those
// surfaces wait for a general tessellator; a refused body is better than a mesh with a wrong wall in
// it. The first face that fails stops the call, with an empty mesh and tri_face and that face
// reported.
//
// The chord error is sample_edges': a circle of radius r whose full turn is cut into n parts lies
// within r (1 - cos(pi / n)) of the chords joining consecutive sample points; per_turn is that n, and
// lines give their two ends only.
//
// The fixed order (D-004). Vertices then edges in index order, then faces in index order and within a
// face the loops in list order and their coedges along next, triangles appended in ear_clip's order or
// in the strip's i order. Nothing depends on a pointer or a hash; the function runs on one thread, so
// the same body gives the same mesh in every build.
//
// Precondition: check_topology and check_geometry (cad/topo/validate.hpp) are both empty for b; in
// particular every live face's every loop has a ring of coedges, every coedge's edge is live, and an
// arc edge's two uses have the same sample count. A face that is nearly degenerate in its plane may
// fail bridge_holes or ear_clip and is reported.
//
// Cost: O(points + triangles), plus ear_clip's (and bridge_holes') on the planar faces.
//
// Thread safety: reads b only, so concurrent calls on one const Body are safe.
//
// Only <array>, <cstddef>, <cstdint>, <optional>, <vector>, cad/geom/plane.hpp,
// cad/math/point2.hpp, cad/math/point3.hpp, cad/mesh/body_mesh.hpp, cad/mesh/bridge_holes.hpp,
// cad/mesh/ear_clip.hpp, cad/mesh/edge_samples.hpp and cad/topo/body.hpp.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/bridge_holes.hpp"
#include "cad/mesh/ear_clip.hpp"
#include "cad/mesh/edge_samples.hpp"
#include "cad/topo/body.hpp"

namespace cad::mesh {

// Why mesh_body failed. none on success.
enum class CurvedMeshError : std::uint8_t {
  none,
  unsupported_face,  // not a plane, and not a cylinder or cone face of the shape below
  bridge_failed,     // bridge_holes failed on a planar face's loops
  ear_clip_failed,   // ear_clip failed on a planar face's bridged ring
};

// On success error == none, mesh the points and triangles, tri_face[i] the face triangle i is from.
// On failure mesh and tri_face are empty and face is the face that failed.
struct CurvedMesh {
  CurvedMeshError error = CurvedMeshError::none;
  TriMesh mesh;
  cad::topo::FaceId face{};
  std::vector<cad::topo::FaceId> tri_face;
};

namespace detail {

// Append the point indices of coedge c, from its start up to (not including) its end.
// In: b, read only; c, a live coedge whose edge is live; slot[k] the point index of vertex k;
// first_interior[e] the first point index of edge e's interior samples; samples[e] the points of edge
// e from its start vertex to its end vertex, as sample_edges gave them (its two ends and k =
// samples[e].size() - 2 interior points).
// Out: appended to out, the start vertex's point index, then the k interior point indices — base + 0 ..
// base + k - 1 along the edge's own direction, reversed from base + k - 1 down to base + 0 when c is
// reversed, in which case the start vertex is edge.v1. Two points are never emitted for one point: the
// end vertex is the next coedge's start, so a ring of coedges closes without repeating a corner.
inline void coedge_points(const cad::topo::Body& b, cad::topo::CoedgeId c,
                          const std::vector<std::uint32_t>& slot,
                          const std::vector<std::uint32_t>& first_interior,
                          const std::vector<std::vector<cad::math::Point3>>& samples,
                          std::vector<std::uint32_t>& out) {
  const cad::topo::Coedge& co = cad::topo::at(b, c);
  const std::size_t ei = co.edge.index;
  const cad::topo::Edge& e = cad::topo::at(b, co.edge);
  const std::size_t k = samples[ei].size() - 2;
  const std::uint32_t base = first_interior[ei];
  out.push_back(slot[co.reversed ? e.v1.index : e.v0.index]);
  for (std::size_t j = 0; j < k; ++j) {
    const std::size_t q = co.reversed ? (k - 1 - j) : j;
    out.push_back(static_cast<std::uint32_t>(static_cast<std::size_t>(base) + q));
  }
}

}  // namespace detail

// The triangle mesh of a body whose faces are planar (lines and arcs in their loops), the cylinder
// walls a recess or a round solid makes or the cone walls a taper or a chamfer makes.
// In: b, a body with no topological or geometric defect (see the file header), in its length unit;
// per_turn, how many segments a full turn of a curve is cut into, as sample_edges takes it. Reads b only.
// Out: on success error == none and face is FaceId{} (invalid): mesh.points is every live vertex in
// index order followed by every edge's interior sample points in edge index order, mesh.tris the
// triangles of every live face in face index order, tri_face the face each of them was cut from. For a
// body of planar faces and straight edges only, the points and triangles are exactly mesh_polyhedron's.
// On the first face that cannot be meshed, error says why, face is that face and mesh and tri_face are
// empty: unsupported_face for a face that is not a plane and not a cylinder or cone wall of the shape
// the file header gives, bridge_failed and ear_clip_failed for a planar face whose loops those steps
// fail on.
// Cost: O(points + triangles), plus ear_clip's and bridge_holes' on the planar faces.
inline CurvedMesh mesh_body(const cad::topo::Body& b, std::uint32_t per_turn) {
  CurvedMesh out;
  std::vector<std::uint32_t> slot(b.vertices.size(), 0);
  out.mesh.points.reserve(b.vertices.size());
  for (std::size_t k = 0; k < b.vertices.size(); ++k) {
    if (!b.vertices[k].alive) continue;
    slot[k] = static_cast<std::uint32_t>(out.mesh.points.size());
    out.mesh.points.push_back(b.vertices[k].point);
  }

  const std::vector<std::vector<cad::math::Point3>> samples = sample_edges(b, per_turn);
  std::vector<std::uint32_t> first_interior(b.edges.size(), 0);
  for (std::size_t e = 0; e < b.edges.size(); ++e) {
    first_interior[e] = static_cast<std::uint32_t>(out.mesh.points.size());
    const std::vector<cad::math::Point3>& s = samples[e];
    for (std::size_t j = 1; j + 1 < s.size(); ++j) {
      out.mesh.points.push_back(s[j]);
    }
  }

  const auto is_line = [&b](cad::topo::CoedgeId c) {
    return cad::topo::at(b, cad::topo::at(b, c).edge).curve.kind == cad::topo::CurveKind::line;
  };

  std::vector<std::uint32_t> ring;
  std::vector<std::uint32_t> a;
  std::vector<std::uint32_t> bb;
  std::vector<std::uint32_t> cc;
  std::vector<std::uint32_t> dd;
  std::vector<cad::topo::CoedgeId> cs;
  std::vector<cad::math::Point2> outer;
  std::vector<std::vector<cad::math::Point2>> holes;
  std::vector<cad::math::Point2> all;
  std::vector<cad::math::Point2> uv;
  for (std::size_t fi = 0; fi < b.faces.size(); ++fi) {
    const cad::topo::Face& f = b.faces[fi];
    if (!f.alive) continue;
    const cad::topo::FaceId fh = cad::topo::make_handle<cad::topo::FaceTag>(fi);
    if (f.surface.kind == cad::topo::SurfaceKind::plane) {
      const cad::geom::Plane& pl = b.planes[f.surface.index];
      ring.clear();
      outer.clear();
      holes.clear();
      bool first_loop = true;
      for (cad::topo::LoopId l = f.first_loop; l.valid(); l = cad::topo::at(b, l).next) {
        if (!first_loop) {
          holes.emplace_back();
        }
        std::vector<cad::math::Point2>& dst = first_loop ? outer : holes.back();
        first_loop = false;
        const cad::topo::CoedgeId c0 = cad::topo::at(b, l).first;
        cad::topo::CoedgeId c = c0;
        const std::size_t begin = ring.size();
        do {
          detail::coedge_points(b, c, slot, first_interior, samples, ring);
          c = cad::topo::at(b, c).next;
        } while (c != c0);
        for (std::size_t k = begin; k < ring.size(); ++k) {
          const std::array<double, 2> q = cad::geom::project(pl, out.mesh.points[ring[k]]);
          dst.push_back(cad::math::Point2{q[0], f.reversed ? -q[1] : q[1]});
        }
      }
      const std::optional<std::vector<std::size_t>> idx = bridge_holes(outer, holes);
      if (!idx) {
        return CurvedMesh{CurvedMeshError::bridge_failed, TriMesh{}, fh, {}};
      }
      all = outer;
      for (const std::vector<cad::math::Point2>& h : holes) {
        all.insert(all.end(), h.begin(), h.end());
      }
      uv.clear();
      uv.reserve(idx->size());
      for (const std::size_t i : *idx) {
        uv.push_back(all[i]);
      }
      const std::optional<std::vector<TriIndex>> t = ear_clip(uv);
      if (!t) {
        return CurvedMesh{CurvedMeshError::ear_clip_failed, TriMesh{}, fh, {}};
      }
      for (const TriIndex& x : *t) {
        out.mesh.tris.push_back(std::array<std::uint32_t, 3>{
            ring[(*idx)[x.a]], ring[(*idx)[x.b]], ring[(*idx)[x.c]]});
        out.tri_face.push_back(fh);
      }
      continue;
    }
    if (f.surface.kind != cad::topo::SurfaceKind::cylinder &&
        f.surface.kind != cad::topo::SurfaceKind::cone) {
      return CurvedMesh{CurvedMeshError::unsupported_face, TriMesh{}, fh, {}};
    }
    std::size_t loop_count = 0;
    cad::topo::LoopId only{};
    for (cad::topo::LoopId l = f.first_loop; l.valid(); l = cad::topo::at(b, l).next) {
      if (loop_count == 0) only = l;
      ++loop_count;
    }
    if (loop_count != 1) {
      return CurvedMesh{CurvedMeshError::unsupported_face, TriMesh{}, fh, {}};
    }
    cs.clear();
    const cad::topo::CoedgeId c0 = cad::topo::at(b, only).first;
    cad::topo::CoedgeId c = c0;
    do {
      cs.push_back(c);
      c = cad::topo::at(b, c).next;
    } while (c != c0 && cs.size() < 5);
    if (cs.size() != 4) {
      return CurvedMesh{CurvedMeshError::unsupported_face, TriMesh{}, fh, {}};
    }
    const std::size_t s0 = is_line(cs[0]) ? 1 : 0;
    const std::array<cad::topo::CoedgeId, 4> o = {cs[s0 % 4], cs[(s0 + 1) % 4], cs[(s0 + 2) % 4],
                                                  cs[(s0 + 3) % 4]};
    if (is_line(o[0]) || !is_line(o[1]) || is_line(o[2]) || !is_line(o[3])) {
      return CurvedMesh{CurvedMeshError::unsupported_face, TriMesh{}, fh, {}};
    }
    a.clear();
    bb.clear();
    cc.clear();
    dd.clear();
    detail::coedge_points(b, o[0], slot, first_interior, samples, a);
    detail::coedge_points(b, o[1], slot, first_interior, samples, bb);
    detail::coedge_points(b, o[2], slot, first_interior, samples, cc);
    detail::coedge_points(b, o[3], slot, first_interior, samples, dd);
    if (a.size() != cc.size()) {
      return CurvedMesh{CurvedMeshError::unsupported_face, TriMesh{}, fh, {}};
    }
    const std::size_t n = a.size();
    a.push_back(bb[0]);
    cc.push_back(dd[0]);
    for (std::size_t i = 0; i < n; ++i) {
      out.mesh.tris.push_back(std::array<std::uint32_t, 3>{a[i], a[i + 1], cc[n - 1 - i]});
      out.tri_face.push_back(fh);
      out.mesh.tris.push_back(std::array<std::uint32_t, 3>{a[i], cc[n - 1 - i], cc[n - i]});
      out.tri_face.push_back(fh);
    }
  }
  out.error = CurvedMeshError::none;
  out.face = cad::topo::FaceId{};
  return out;
}

}  // namespace cad::mesh
