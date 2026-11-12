// body_mesh.hpp — the triangle mesh of a body whose faces are planar, each with one loop or with holes
// (T-081, T-091), the step between the B-rep and STL export (SPEC §13, `mesh` module).
//
// What this is for. Display, STL/3MF export, and a mesh volume that checks polyhedron_volume
// (cad/topo/volume.hpp): the same solid measured through the mesh's triangles.
//
// Why points are the live vertices only, and compact. An exporter needs no dead entries — a killed
// vertex is not part of the model — and dropping it keeps every index in tris the position of a point.
// slot[k] is where vertex k went in points, so a vertex index maps to a point index with one array
// read. Live vertices no face uses stay, in index order: which vertices a face uses is not asked here.
//
// Why the ring is projected onto the face's own plane. ear_clip (cad/mesh/ear_clip.hpp) triangulates a
// polygon in 2D, and a planar face lies in its plane within the body's tolerance, so the orthogonal
// projection moves its ring vertices by that little. cad::geom::project is the plane's own 2D frame:
// the (u, v) the face's own surface is parameterized by.
//
// Why v is mirrored for a reversed face. The ring runs anticlockwise about the face's outward normal;
// in plane coordinates (u, v) that is anticlockwise when the outward normal is the plane normal, and
// clockwise when the face is reversed, which negating v undoes. ear_clip keeps the anticlockwise order
// it is given, so every triangle is anticlockwise seen from outside.
//
// Why a hole ring comes out clockwise after the same mirroring. A hole loop runs clockwise about the
// face's outward normal (cad/topo/body.hpp, "Orientation conventions"), the opposite way to the outer
// ring, so the projection and the v mirroring that turn the outer ring anticlockwise turn a hole ring
// clockwise — the way bridge_holes wants its holes — whether or not the face is reversed.
//
// Why the result is closed and consistently oriented for a valid closed body. Each edge of the body is
// used by two coedges, one in each neighbouring face's ring, running opposite ways (cad/topo/body.hpp,
// "Orientation conventions"), so its two directed appearances in the mesh cancel; ear_clip keeps the
// ring's boundary edges in their direction, so nothing else is left over. Inside one face the same holds
// for a hole: each of the hole loop's edges appears in the bridged ring in its own direction once, and
// each bridge edge appears twice in opposite directions, which ear_clip uses once each way.
//
// Why a face with holes is meshed by bridging. ear_clip takes one ring, so a face's loops are projected
// to the plane in list order — the first loop as the outer ring, each further loop as a hole — and
// bridge_holes (cad/mesh/bridge_holes.hpp) joins them into one ring of indices into the loops
// concatenated the same way. The points at those indices go to ear_clip; every index of the result
// names a ring vertex, so a triangle maps back to vertices through the same array the projection was
// built from. With one loop bridge_holes returns 0 .. n-1, so the projected ring is the ring and the
// triangles are the ones this file gave before bridging existed.
//
// The fixed order (D-004). Faces are visited in ascending index order and their triangles appended in
// ear_clip's order, so the same body always gives the same mesh, in every build and at any thread
// count (this function runs on one thread).
//
// The two maps back to the body. tri_face[i] is the face triangle i of mesh.tris was cut from,
// point_vertex[p] the vertex point p of mesh.points is. They are filled in the same fixed order as the
// mesh, one entry per triangle and per point, so the triangles of one face are contiguous and the faces
// appear in ascending index order. The boolean design (docs/algorithms/booleans.md, step 1) decides
// whether an edge of one body crosses a face of the other with exact tests against that face's
// triangles, and needs the triangles grouped by face and the vertices they join; display and export get
// the same from the other side — picking a triangle names a face.
//
// The error order. Within one face: not_planar_face is tested first, then bridge_failed on the
// projected loops, then ear_clip_failed on the bridged ring. Faces are tested in index order and the
// first failure returns at once, so whichever face fails first is reported whatever its reason.
//
// Precondition: check_topology (cad/topo/validate.hpp) and check_geometry (cad/topo/validate_geometry)
// are both empty for b; in particular every live face's every loop has a ring, which is what makes the
// walk below terminate. The projection rounds; a face that is nearly degenerate in its plane may fail
// bridge_holes or ear_clip and is reported.
//
// Cost: O(sum of bridge_holes and ear_clip costs) plus O(V).
//
// Thread safety: reads b only, so concurrent calls on one const Body are safe.
//
// Only <array>, <cstddef>, <cstdint>, <optional>, <utility>, <vector>, cad/geom/plane.hpp,
// cad/math/point2.hpp, cad/math/point3.hpp, cad/mesh/bridge_holes.hpp, cad/mesh/ear_clip.hpp and
// cad/topo/body.hpp.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/mesh/bridge_holes.hpp"
#include "cad/mesh/ear_clip.hpp"
#include "cad/topo/body.hpp"

namespace cad::mesh {

// A triangle mesh: points, and triangles as three indices into points, anticlockwise seen from the
// side the surface faces (outside, for a mesh of a closed body).
struct TriMesh {
  std::vector<cad::math::Point3> points;
  std::vector<std::array<std::uint32_t, 3>> tris;
};

// Why mesh_polyhedron stopped.
enum class MeshError : std::uint8_t {
  none,
  not_planar_face,  // a live face's surface.kind is not cad::topo::SurfaceKind::plane
  bridge_failed,    // bridge_holes found no bridged ring for a face's projected loops
  ear_clip_failed,  // ear_clip found no triangulation of a face's (bridged) projected ring
};

// The result of meshing a body: on success error == none, mesh is the mesh and face is FaceId{}
// (invalid); otherwise mesh is empty (TriMesh{}), face is the face that failed and both maps are empty.
// tri_face[i] is the face triangle i of mesh.tris came from and point_vertex[p] the vertex point p of
// mesh.points is, so a triangle names a face and a point a vertex without searching the body.
struct MeshBuild {
  MeshError error = MeshError::none;
  TriMesh mesh;
  cad::topo::FaceId face{};
  std::vector<cad::topo::FaceId> tri_face;        // one per triangle of mesh.tris: the face it is from
  std::vector<cad::topo::VertexId> point_vertex;  // one per point of mesh.points: the vertex it is
};

// The triangle mesh of a body whose faces are planar, each with one loop or with holes.
// In: b, a body with no topological or geometric defect (see the file header). Reads b only.
// Out: the mesh, or the first failure and the face that caused it (see the file header for both).
// points is the point of every live vertex of b in vertex index order, point_vertex the live vertex
// handles in the same order; tris is the triangles of every live face in index order, each indexing
// points through the live-vertex slots, and tri_face their face, one entry per triangle. A face's loops
// are projected to its plane in list order, the first as the outer ring and each further one as a hole,
// joined by bridge_holes and triangulated by ear_clip; a face with one loop is meshed as it was before
// holes were supported. A face on a surface that is not a plane, a face whose projected loops
// bridge_holes gives no ring for and a face whose bridged ring ear_clip cannot triangulate are all
// reported, not meshed. On failure both maps are empty, like the mesh. Cost: O(sum of bridge_holes and
// ear_clip costs) plus O(V).
inline MeshBuild mesh_polyhedron(const cad::topo::Body& b) {
  std::vector<std::uint32_t> slot(b.vertices.size(), 0);
  MeshBuild out{};
  out.mesh.points.reserve(b.vertices.size());
  for (std::size_t k = 0; k < b.vertices.size(); ++k) {
    if (!b.vertices[k].alive) continue;
    slot[k] = static_cast<std::uint32_t>(out.mesh.points.size());
    out.mesh.points.push_back(b.vertices[k].point);
    out.point_vertex.push_back(cad::topo::make_handle<cad::topo::VertexTag>(k));
  }

  std::vector<cad::topo::VertexId> ring;
  std::vector<cad::math::Point2> outer;
  std::vector<std::vector<cad::math::Point2>> holes;
  std::vector<cad::math::Point2> all;
  std::vector<cad::math::Point2> uv;
  for (std::size_t fi = 0; fi < b.faces.size(); ++fi) {
    const cad::topo::Face& f = b.faces[fi];
    if (!f.alive) continue;
    const cad::topo::FaceId fh = cad::topo::make_handle<cad::topo::FaceTag>(fi);
    if (f.surface.kind != cad::topo::SurfaceKind::plane) {
      return MeshBuild{MeshError::not_planar_face, TriMesh{}, fh, {}, {}};
    }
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
      do {
        const cad::topo::VertexId v = cad::topo::start(b, c);
        ring.push_back(v);
        const std::array<double, 2> q = cad::geom::project(pl, cad::topo::at(b, v).point);
        dst.push_back(cad::math::Point2{q[0], f.reversed ? -q[1] : q[1]});
        c = cad::topo::at(b, c).next;
      } while (c != c0);
    }
    const std::optional<std::vector<std::size_t>> idx = bridge_holes(outer, holes);
    if (!idx) {
      return MeshBuild{MeshError::bridge_failed, TriMesh{}, fh, {}, {}};
    }
    // The points of the bridged ring, indexed the way bridge_holes indexes them: outer, then each hole.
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
      return MeshBuild{MeshError::ear_clip_failed, TriMesh{}, fh, {}, {}};
    }
    for (const TriIndex& x : *t) {
      out.mesh.tris.push_back(std::array<std::uint32_t, 3>{
          slot[ring[(*idx)[x.a]].index], slot[ring[(*idx)[x.b]].index], slot[ring[(*idx)[x.c]].index]});
      out.tri_face.push_back(fh);
    }
  }
  out.error = MeshError::none;
  out.face = cad::topo::FaceId{};
  return out;
}

}  // namespace cad::mesh
