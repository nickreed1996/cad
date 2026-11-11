// body_mesh.hpp — the triangle mesh of a body whose faces are planar and have one loop each (T-081),
// the step between the B-rep and STL export (SPEC §13, `mesh` module).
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
// Why the result is closed and consistently oriented for a valid closed body. Each edge of the body is
// used by two coedges, one in each neighbouring face's ring, running opposite ways (cad/topo/body.hpp,
// "Orientation conventions"), so its two directed appearances in the mesh cancel; ear_clip keeps the
// ring's boundary edges in their direction, so nothing else is left over.
//
// Why faces with holes are rejected for now. Bridging a hole into its outer ring is a later task, so a
// second loop of a face is reported instead of meshed.
//
// The fixed order (D-004). Faces are visited in ascending index order and their triangles appended in
// ear_clip's order, so the same body always gives the same mesh, in every build and at any thread
// count (this function runs on one thread).
//
// The error order. Within one face: not_planar_face is tested before face_with_holes, and
// ear_clip_failed after both. Faces are tested in index order and the first failure returns at once, so
// whichever face fails first is reported whatever its reason.
//
// Precondition: check_topology (cad/topo/validate.hpp) and check_geometry (cad/topo/validate_geometry)
// are both empty for b; in particular every live face's loop has a ring, which is what makes the walk
// below terminate. The projection rounds; a face that is nearly degenerate in its plane may fail
// ear_clip and is reported.
//
// Cost: O(sum of ear_clip costs) plus O(V).
//
// Thread safety: reads b only, so concurrent calls on one const Body are safe.
//
// Only <array>, <cstddef>, <cstdint>, <optional>, <utility>, <vector>, cad/geom/plane.hpp,
// cad/math/point2.hpp, cad/math/point3.hpp, cad/mesh/ear_clip.hpp and cad/topo/body.hpp.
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
  face_with_holes,  // a live face has more than one loop
  ear_clip_failed,  // ear_clip found no triangulation of a face's projected ring
};

// The result of meshing a body: on success error == none, mesh is the mesh and face is FaceId{}
// (invalid); otherwise mesh is empty (TriMesh{}) and face is the face that failed.
struct MeshBuild {
  MeshError error = MeshError::none;
  TriMesh mesh;
  cad::topo::FaceId face{};
};

// The triangle mesh of a body whose faces are planar, each with one loop.
// In: b, a body with no topological or geometric defect (see the file header). Reads b only.
// Out: the mesh, or the first failure and the face that caused it (see the file header for both).
// points is the point of every live vertex of b in vertex index order; tris is the triangles of every
// live face in index order, each indexing points through the live-vertex slots. A face on a surface
// that is not a plane, a face with more than one loop and a face whose projected ring ear_clip cannot
// triangulate are all reported, not meshed. Cost: O(sum of ear_clip costs) plus O(V).
inline MeshBuild mesh_polyhedron(const cad::topo::Body& b) {
  std::vector<std::uint32_t> slot(b.vertices.size(), 0);
  MeshBuild out{};
  out.mesh.points.reserve(b.vertices.size());
  for (std::size_t k = 0; k < b.vertices.size(); ++k) {
    if (!b.vertices[k].alive) continue;
    slot[k] = static_cast<std::uint32_t>(out.mesh.points.size());
    out.mesh.points.push_back(b.vertices[k].point);
  }

  std::vector<cad::topo::VertexId> ring;
  std::vector<cad::math::Point2> uv;
  for (std::size_t fi = 0; fi < b.faces.size(); ++fi) {
    const cad::topo::Face& f = b.faces[fi];
    if (!f.alive) continue;
    const cad::topo::FaceId fh = cad::topo::make_handle<cad::topo::FaceTag>(fi);
    if (f.surface.kind != cad::topo::SurfaceKind::plane) {
      return MeshBuild{MeshError::not_planar_face, TriMesh{}, fh};
    }
    const cad::topo::LoopId l = f.first_loop;
    if (cad::topo::at(b, l).next.valid()) {
      return MeshBuild{MeshError::face_with_holes, TriMesh{}, fh};
    }
    const cad::geom::Plane& pl = b.planes[f.surface.index];
    ring.clear();
    uv.clear();
    const cad::topo::CoedgeId c0 = cad::topo::at(b, l).first;
    cad::topo::CoedgeId c = c0;
    do {
      const cad::topo::VertexId v = cad::topo::start(b, c);
      ring.push_back(v);
      const std::array<double, 2> q = cad::geom::project(pl, cad::topo::at(b, v).point);
      uv.push_back(cad::math::Point2{q[0], f.reversed ? -q[1] : q[1]});
      c = cad::topo::at(b, c).next;
    } while (c != c0);
    const std::optional<std::vector<TriIndex>> t = ear_clip(uv);
    if (!t) {
      return MeshBuild{MeshError::ear_clip_failed, TriMesh{}, fh};
    }
    for (const TriIndex& x : *t) {
      out.mesh.tris.push_back(std::array<std::uint32_t, 3>{slot[ring[x.a].index], slot[ring[x.b].index],
                                                           slot[ring[x.c].index]});
    }
  }
  out.error = MeshError::none;
  out.face = cad::topo::FaceId{};
  return out;
}

}  // namespace cad::mesh
