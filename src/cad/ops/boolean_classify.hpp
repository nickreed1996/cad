// boolean_classify.hpp — `classify_pieces`: whether every piece that boolean_pieces (T-115) cut lies
// inside the other body (T-116, step 4 of docs/algorithms/booleans.md "Method" and "Phase 1").
//
// What this is for. The boolean keeps the parts of a's faces that are outside b and the parts of b's
// faces that are outside a, so before anything is stitched it has to know, for each piece, which side of
// the other body it is on. One probe point per piece answers that, and the answer comes back next to the
// point that decided it, so a later step can report the piece the way its decider was measured.
//
// Why one interior point classifies a whole piece. A piece is a connected region of a face, bounded by
// that face's edges and by the segments where the face meets the other body's surface. Its interior
// touches none of those segments: in generic position every place where the face and the other body's
// surface meet lies on one of them, and they are the piece's boundary. The interior is therefore
// connected and disjoint from that surface, so it lies entirely on one side of it and any one interior
// point says which side. The point has to be strictly inside, since a point on the boundary is on the
// other surface and decides nothing.
//
// Why the largest ear-clip triangle's centroid. The piece is triangulated the way mesh_polyhedron
// triangulates a face — bridge_holes then ear_clip — and the centroid of a triangle is strictly inside
// it, so the centroid of any triangle of that triangulation is strictly inside the piece. The largest
// triangle is used rather than the first so the probe stays well away from the piece's boundary, where
// the rounding of the lift back to 3D could otherwise move it to the other side of that surface. Which
// triangle counts as largest is decided by the fixed formula in detail::interior_point (largest area2,
// first wins a tie), so the probe and the answer are bit-identical in every build (D-004). The lift is
// detail::from_frame, the exact inverse of the in_frame projection boolean_pieces cut the piece with.
//
// Why on and undecided are errors in phase 1. A probe that point_in_mesh puts on the other body's
// surface means the piece is not in generic position (docs/algorithms/booleans.md "Phase 1"): that point
// is on the surface the piece is supposed to be on one side of, so it classifies nothing. undecided means
// every ray point_in_mesh tried was degenerate. Neither case is answered by a guess: dropping a piece
// that should be kept or keeping one that should be dropped builds an invalid body, so both are reported
// with the body, face and piece they happened on.
//
// The order. inside and probes are shaped like p.faces and its pieces — one row per FacePieces in order,
// one entry per piece in that piece's order — which is the order boolean_pieces itself fixed (D-004).
//
// Precondition: p is boolean_pieces(a, b, ...) on success (or a list with the same meaning) and every
// face named in p has a plane. Not checked.
//
// Cost: meshing both bodies, plus per face O(P) for the frame and per piece the ear clip and one
// point_in_mesh (O(T) for T triangles of the other mesh).
//
// Thread safety: reads its arguments only, so concurrent calls on one const pair of bodies are safe.
//
// Only <cstddef>, <cstdint>, <optional>, <vector>, "cad/geom/plane.hpp", "cad/math/point2.hpp",
// "cad/math/point3.hpp", "cad/math/split_polygon.hpp", "cad/mesh/body_mesh.hpp",
// "cad/mesh/bridge_holes.hpp", "cad/mesh/ear_clip.hpp", "cad/mesh/point_in_mesh.hpp",
// "cad/ops/boolean_pieces.hpp" and "cad/topo/body.hpp".
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/split_polygon.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/bridge_holes.hpp"
#include "cad/mesh/ear_clip.hpp"
#include "cad/mesh/point_in_mesh.hpp"
#include "cad/ops/boolean_pieces.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why classify_pieces stopped. none on success.
enum class ClassifyError : std::uint8_t {
  none,
  mesh_failed,        // mesh_polyhedron failed on a (which 0) or b (which 1); face = its failing face
  no_interior_point,  // the piece has no triangle of positive area (bridge_holes or ear_clip failed, or
                      // every triangle is flat)
  on_boundary,        // the probe is on the other body's surface (point_in_mesh gave on)
  undecided,          // point_in_mesh gave undecided
};

// On success error == none; inside[i][k] says whether piece k of p.faces[i] is inside the other body and
// probes[i][k] is the point that decided it (both shaped like p.faces and its pieces). Otherwise inside
// and probes are empty and which, face (p.faces[i].face, or the failing face for mesh_failed) and piece
// say where.
struct ClassifyResult {
  ClassifyError error = ClassifyError::none;
  std::vector<std::vector<bool>> inside;
  std::vector<std::vector<cad::math::Point3>> probes;
  std::uint8_t which = 0;
  cad::topo::FaceId face{};
  std::uint32_t piece = 0;
};

namespace detail {

// A point strictly inside the piece, in the same 2D frame as pts (pts[id] is the point of global id id).
// In: pts, the face's projected point table, the one boolean_pieces cut the piece with; piece, that
// piece, whose rings hold ids into it.
// Out: the centroid of the piece's largest ear-clip triangle, or std::nullopt when bridge_holes or
// ear_clip gives the piece no ring, or when no triangle of that triangulation has positive area.
// Steps: outer = pts of rings[0] in order; holes = pts of each further ring; idx = bridge_holes(outer,
// holes); all = outer then each hole concatenated; ring = all[i] for i in *idx; tris = ear_clip(ring).
// For each triangle (p, q, r) = (ring[t.a], ring[t.b], ring[t.c]) in order:
// area2 = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x); the first triangle with the largest
// area2 > 0.0 wins (a later one only when its area2 is strictly larger). The result is
// Point2{(p.x + q.x + r.x) / 3.0, (p.y + q.y + r.y) / 3.0} of that winner. Reads its arguments only.
inline std::optional<cad::math::Point2> interior_point(const std::vector<cad::math::Point2>& pts,
                                                       const cad::math::Piece& piece) {
  std::vector<cad::math::Point2> outer;
  outer.reserve(piece.rings[0].size());
  for (const std::uint32_t id : piece.rings[0]) outer.push_back(pts[id]);
  std::vector<std::vector<cad::math::Point2>> holes;
  std::vector<cad::math::Point2> all = outer;
  for (std::size_t r = 1; r < piece.rings.size(); ++r) {
    std::vector<cad::math::Point2> h;
    h.reserve(piece.rings[r].size());
    for (const std::uint32_t id : piece.rings[r]) h.push_back(pts[id]);
    all.insert(all.end(), h.begin(), h.end());
    holes.push_back(std::move(h));
  }
  const std::optional<std::vector<std::size_t>> idx = cad::mesh::bridge_holes(outer, holes);
  if (!idx) return std::nullopt;
  std::vector<cad::math::Point2> ring;
  ring.reserve(idx->size());
  for (const std::size_t i : *idx) ring.push_back(all[i]);
  const std::optional<std::vector<cad::mesh::TriIndex>> tris = cad::mesh::ear_clip(ring);
  if (!tris) return std::nullopt;

  // The largest triangle of area2 > 0.0; the first one wins a tie, so the fixed ear-clip order decides.
  double best = 0.0;
  bool found = false;
  std::size_t wa = 0;
  std::size_t wb = 0;
  std::size_t wc = 0;
  for (const cad::mesh::TriIndex& t : *tris) {
    const cad::math::Point2& p = ring[t.a];
    const cad::math::Point2& q = ring[t.b];
    const cad::math::Point2& r = ring[t.c];
    const double area2 = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    if (area2 > best) {
      best = area2;
      wa = t.a;
      wb = t.b;
      wc = t.c;
      found = true;
    }
  }
  if (!found) return std::nullopt;
  const cad::math::Point2& p = ring[wa];
  const cad::math::Point2& q = ring[wb];
  const cad::math::Point2& r = ring[wc];
  return cad::math::Point2{(p.x + q.x + r.x) / 3.0, (p.y + q.y + r.y) / 3.0};
}

// The inverse of in_frame: (pl.origin + pl.x_dir * q.x) + pl.y_dir * v, with v = -q.y for a reversed
// face and q.y otherwise. Evaluated in exactly that order, the order point_at uses, so lifting the point
// the frame was built with gives the same 3D point's coordinates back within the frame's own rounding.
inline cad::math::Point3 from_frame(const cad::geom::Plane& pl, bool reversed,
                                    cad::math::Point2 q) noexcept {
  const double v = reversed ? -q.y : q.y;
  return (pl.origin + pl.x_dir * q.x) + pl.y_dir * v;
}

}  // namespace detail

// Inside or outside the other body, for every piece of p.
// Preconditions: p is boolean_pieces(a, b, ...) on success (or a list with the same meaning); every face
// named in p has a plane. Not checked. Reads a, b and p only.
// Out: error == none with inside and probes shaped like p.faces and its pieces, or the first failure
// (ClassifyError) with which, face and piece saying where and inside and probes empty.
// Steps:
//   1. ma = mesh_polyhedron(a); on error: mesh_failed, which 0, face ma.face. Then mb likewise, which 1.
//   2. For each FacePieces fp of p.faces in order, with x its body (a for which 0, b for 1), other the
//      other body's mesh (mb.mesh for which 0, ma.mesh for 1), pl its face's plane and rev its face's
//      reversed flag: pts = detail::in_frame(pl, rev, q) for every q in p.points, in order. Append an
//      empty row to inside and to probes. For each piece k in order:
//      uv = detail::interior_point(pts, piece) (nullopt: no_interior_point); probe =
//      detail::from_frame(pl, rev, *uv); side = point_in_mesh(other, probe): on gives on_boundary,
//      undecided gives undecided; otherwise append side == inside and the probe.
//   The first error returns at once with which, face and piece.
// Cost: meshing both bodies, plus per face O(P) for the frame and per piece the ear clip and one
// point_in_mesh (O(T) for T triangles of the other mesh). Thread safety: reads its arguments only.
inline ClassifyResult classify_pieces(const cad::topo::Body& a, const cad::topo::Body& b,
                                      const PiecesResult& p) {
  ClassifyResult res;
  const cad::mesh::MeshBuild ma = cad::mesh::mesh_polyhedron(a);
  if (ma.error != cad::mesh::MeshError::none) {
    res.error = ClassifyError::mesh_failed;
    res.which = 0;
    res.face = ma.face;
    return res;
  }
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(b);
  if (mb.error != cad::mesh::MeshError::none) {
    res.error = ClassifyError::mesh_failed;
    res.which = 1;
    res.face = mb.face;
    return res;
  }
  for (const FacePieces& fp : p.faces) {
    const cad::topo::Body& x = fp.which == 0 ? a : b;
    const cad::mesh::TriMesh& other = fp.which == 0 ? mb.mesh : ma.mesh;
    const cad::topo::Face& f = x.faces[fp.face.index];
    const cad::geom::Plane& pl = x.planes[f.surface.index];
    const bool rev = f.reversed;
    std::vector<cad::math::Point2> pts;
    pts.reserve(p.points.size());
    for (const cad::math::Point3& q : p.points) {
      pts.push_back(detail::in_frame(pl, rev, q));
    }
    res.inside.emplace_back();
    res.probes.emplace_back();
    for (std::uint32_t k = 0; k < fp.pieces.size(); ++k) {
      const std::optional<cad::math::Point2> uv = detail::interior_point(pts, fp.pieces[k]);
      ClassifyError err = ClassifyError::none;
      if (!uv) {
        err = ClassifyError::no_interior_point;
      } else {
        const cad::math::Point3 probe = detail::from_frame(pl, rev, *uv);
        const cad::mesh::MeshSide side = cad::mesh::point_in_mesh(other, probe);
        if (side == cad::mesh::MeshSide::on) {
          err = ClassifyError::on_boundary;
        } else if (side == cad::mesh::MeshSide::undecided) {
          err = ClassifyError::undecided;
        } else {
          res.inside.back().push_back(side == cad::mesh::MeshSide::inside);
          res.probes.back().push_back(probe);
        }
      }
      if (err != ClassifyError::none) {
        res.error = err;
        res.which = fp.which;
        res.face = fp.face;
        res.piece = k;
        res.inside.clear();
        res.probes.clear();
        return res;
      }
    }
  }
  return res;
}

}  // namespace cad::ops
