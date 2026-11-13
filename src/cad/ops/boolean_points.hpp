// boolean_points.hpp — `boolean_points`: for two bodies with planar faces, every point where an edge
// of one crosses a face of the other, or the first degenerate configuration found (T-113, step 1 of
// docs/algorithms/booleans.md "Method" and "Phase 1").
//
// Why one record per crossing. Each crossing is computed once here and the later steps refer to it by
// its position in the list, so the two faces that meet along an intersection segment use the same
// points.
//
// Why every decision is an exact sign. Whether an edge crosses a face is decided with `orient3d` and
// `orient2d` (cad/math/predicates3d.hpp, cad/math/predicates.hpp) against the triangles that face was
// meshed into: the decision for a face has to agree with the decision for the neighbouring face that
// shares an edge with it, and exact tests on the same triangles guarantee that. A test on projected or
// rounded coordinates could count a crossing twice or never, which makes a wrong solid rather than a
// slightly off one. Only the crossing point's coordinates are rounded.
//
// Why a diagonal hit counts once. A face's triangles meet each other along diagonals that are not edges
// of the face; a crossing that lands exactly on one of them is seen by the triangle on each side. Such a
// hit is remembered in `diag` and counts once for the face, so the crossing is neither lost nor
// doubled.
//
// Why t uses the face's plane. Every triangle of the face lies in that plane, so t = dp / (dp - dq),
// with dp and dq the signed distances of the edge's ends to it, is the fraction of the edge at which
// the crossing lies. The point p + (q - p) * t is rounded once, stored in the Crossing, and then used
// by its position in the list, never recomputed.
//
// The degenerate errors. vertex_on_face: an end of the edge lies on the face. edge_in_plane: the edge
// lies in the plane of one of the face's triangles and meets it. edge_meets_edge: the edge crosses the
// face exactly on one of its edges or vertices. bent_face: the edge crosses one face more than once.
// Phase 1 refuses each of them rather than guessing at an answer (booleans.md, "Phase 1"): the tool
// bodies overshoot the body being edited, so the bracket does not produce them.
//
// The order. Crossings come in `which` order (a's edges against b's faces, then b's against a's), then
// by edge index in the body whose edges they are, then by the order the faces appear in the other
// body's mesh. That order is part of the result (D-004).
//
// Cost: O(E_a * T_b + E_b * T_a) orient3d calls for E edges and T triangles, plus meshing both bodies.
//
// Thread safety: reads a and b only, so concurrent calls on one pair of const bodies are safe.
//
// Only <array>, <cstddef>, <cstdint>, <set>, <utility>, <vector>, "cad/geom/plane.hpp",
// "cad/math/point2.hpp", "cad/math/point3.hpp", "cad/math/predicates.hpp",
// "cad/math/predicates3d.hpp", "cad/math/segment2.hpp", "cad/mesh/body_mesh.hpp",
// "cad/mesh/point_in_mesh.hpp" and "cad/topo/body.hpp".
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/predicates.hpp"
#include "cad/math/predicates3d.hpp"
#include "cad/math/segment2.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/point_in_mesh.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// One crossing: edge `edge` of one body crosses face `face` of the other at `point`, the fraction `t`
// of the way from the edge's v0 to its v1. which == 0: the edge is a's and the face is b's; which == 1:
// the edge is b's and the face is a's.
struct Crossing {
  std::uint8_t which = 0;
  cad::topo::EdgeId edge{};
  cad::topo::FaceId face{};
  cad::math::Point3 point{0.0, 0.0, 0.0};
  double t = 0.0;
};

// Why boolean_points stopped. none on success. Every other value is a configuration phase 1 does not
// handle (booleans.md, "Phase 1"), reported with the edge and face where it was found.
enum class PointsError : std::uint8_t {
  none,
  mesh_failed,     // mesh_polyhedron failed on a (which 0) or b (which 1); face = its failing face
  vertex_on_face,  // an end of the edge lies on the face (on one of its triangles)
  edge_in_plane,   // the edge lies in the plane of one of the face's triangles and meets it
  edge_meets_edge, // the edge crosses the face exactly on its boundary (an edge or a vertex of it)
  bent_face,       // the edge crosses the face's triangles more than once (the face is not planar
                   // enough)
};

// The result: on success error == none and crossings is the list; otherwise crossings is empty and
// which, edge and face say where (edge invalid for mesh_failed).
struct PointsResult {
  PointsError error = PointsError::none;
  std::vector<Crossing> crossings;
  std::uint8_t which = 0;
  cad::topo::EdgeId edge{};
  cad::topo::FaceId face{};
};

namespace detail {

// True when the segment p-q, lying in the plane of the triangle a, b, c, meets the closed triangle.
// In: a, b, c, p, q with finite coordinates, p and q in the plane of a, b, c (the caller has checked
// orient3d(a, b, c, p) == orient3d(a, b, c, q) == 0); all read only.
// Out: true when either end lies on the closed triangle (its interior, an edge or a corner), or the two
// segments overlap or cross. A segment strictly inside the triangle gives true through its ends, a
// segment strictly outside gives false.
// How: the first axis in the order 2, 1, 0 whose projection of a, b, c is a proper triangle projects p
// and q too — an exact projection keeps two segments in the same plane meeting if and only if their
// projections meet — and classify_segments (cad/math/segment2.hpp) answers for the triangle's edges
// da-db, db-dc and dc-da in that order. A flat triangle has no such axis and gives false. Cost: O(1).
// Thread safety: no state.
inline bool coplanar_segment_meets(cad::math::Point3 a, cad::math::Point3 b, cad::math::Point3 c,
                                   cad::math::Point3 p, cad::math::Point3 q) noexcept {
  if (cad::mesh::detail::on_triangle(a, b, c, p) || cad::mesh::detail::on_triangle(a, b, c, q)) {
    return true;
  }
  for (const int axis : {2, 1, 0}) {
    const cad::math::Point2 da = cad::mesh::detail::drop(a, axis);
    const cad::math::Point2 db = cad::mesh::detail::drop(b, axis);
    const cad::math::Point2 dc = cad::mesh::detail::drop(c, axis);
    if (cad::math::orient2d(da, db, dc) == 0) continue;
    const cad::math::Point2 dp = cad::mesh::detail::drop(p, axis);
    const cad::math::Point2 dq = cad::mesh::detail::drop(q, axis);
    return cad::math::classify_segments(dp, dq, da, db)
               != cad::math::SegmentIntersection::None
        || cad::math::classify_segments(dp, dq, db, dc) != cad::math::SegmentIntersection::None
        || cad::math::classify_segments(dp, dq, dc, da) != cad::math::SegmentIntersection::None;
  }
  return false;
}

}  // namespace detail

// Every crossing of an edge of a with a face of b, then of an edge of b with a face of a.
// In: a and b, two bodies whose faces are planar, read only. Precondition: mesh_polyhedron succeeds for
// both (cad/mesh/body_mesh.hpp), which needs a topologically and geometrically valid body.
// Out: on success, error == none and crossings holds one Crossing per crossing, in which order (0 then
// 1), then by edge index in the body whose edge it is, then by the order the faces appear in the other
// body's mesh; which, edge and face are left at their default. Otherwise crossings is empty and error,
// which, edge and face name the first degenerate configuration found: mesh_failed (face is the failing
// face of a (which 0) or b (which 1), edge is not set), vertex_on_face, edge_in_plane, edge_meets_edge
// or bent_face.
// How: for each of the two directions, mesh the body whose faces are tested, group its triangles by
// face (contiguous, ascending face index), and for every live edge of the other body test that edge
// against every triangle of every face with orient3d, counting one crossing per face (a hit on a
// diagonal between the face's own triangles counts once for the face), stopping at the first
// degenerate sign pattern; t then comes from the face's own plane. Cost and the exact-sign rule are in
// the file header. Thread safety: reads a and b only.
inline PointsResult boolean_points(const cad::topo::Body& a, const cad::topo::Body& b) {
  PointsResult res{};
  const cad::mesh::MeshBuild ma = cad::mesh::mesh_polyhedron(a);
  if (ma.error != cad::mesh::MeshError::none) {
    res.error = PointsError::mesh_failed;
    res.which = 0;
    res.face = ma.face;
    return res;
  }
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(b);
  if (mb.error != cad::mesh::MeshError::none) {
    res.error = PointsError::mesh_failed;
    res.which = 1;
    res.face = mb.face;
    return res;
  }

  for (int which = 0; which < 2; ++which) {
    const cad::topo::Body& x = which == 0 ? a : b;
    const cad::topo::Body& y = which == 0 ? b : a;
    const cad::mesh::MeshBuild& m = which == 0 ? mb : ma;

    // Y: y's live edges as unordered pairs of vertex indices.
    std::set<std::pair<std::uint32_t, std::uint32_t>> live;
    for (const cad::topo::Edge& e : y.edges) {
      if (!e.alive) continue;
      std::uint32_t lo = e.v0.index;
      std::uint32_t hi = e.v1.index;
      if (hi < lo) std::swap(lo, hi);
      live.insert(std::make_pair(lo, hi));
    }

    // y's faces in the order their triangles appear in m: face handle, first triangle, one past last.
    std::vector<std::pair<cad::topo::FaceId, std::array<std::size_t, 2>>> groups;
    for (std::size_t i = 0; i < m.tri_face.size(); ++i) {
      if (!groups.empty() && groups.back().first.index == m.tri_face[i].index) {
        groups.back().second[1] = i + 1;
      } else {
        groups.push_back(std::make_pair(m.tri_face[i], std::array<std::size_t, 2>{i, i + 1}));
      }
    }

    for (std::size_t ei = 0; ei < x.edges.size(); ++ei) {
      if (!x.edges[ei].alive) continue;
      const cad::topo::EdgeId e = cad::topo::make_handle<cad::topo::EdgeTag>(ei);
      const cad::math::Point3 p = cad::topo::at(x, cad::topo::at(x, e).v0).point;
      const cad::math::Point3 q = cad::topo::at(x, cad::topo::at(x, e).v1).point;

      for (const std::pair<cad::topo::FaceId, std::array<std::size_t, 2>>& g : groups) {
        const cad::topo::FaceId fh = g.first;
        const std::uint8_t w = static_cast<std::uint8_t>(which);

        // The degenerate answer: stop with this edge and face.
        auto stop = [&](PointsError err) {
          res.error = err;
          res.which = w;
          res.edge = e;
          res.face = fh;
          res.crossings.clear();
          return res;
        };

        int hits = 0;
        bool diag = false;
        for (std::size_t i = g.second[0]; i < g.second[1]; ++i) {
          const std::array<std::uint32_t, 3>& tri = m.mesh.tris[i];
          const cad::math::Point3 ta = m.mesh.points[tri[0]];
          const cad::math::Point3 tb = m.mesh.points[tri[1]];
          const cad::math::Point3 tc = m.mesh.points[tri[2]];
          const int op = cad::math::orient3d(ta, tb, tc, p);
          const int oq = cad::math::orient3d(ta, tb, tc, q);
          if (op == 0 && oq == 0) {
            if (detail::coplanar_segment_meets(ta, tb, tc, p, q)) return stop(PointsError::edge_in_plane);
            continue;
          }
          if (op == 0 || oq == 0) {
            const cad::math::Point3 z = op == 0 ? p : q;
            if (cad::mesh::detail::on_triangle(ta, tb, tc, z)) return stop(PointsError::vertex_on_face);
            continue;
          }
          if (op == oq) continue;
          const int e1 = cad::math::orient3d(p, q, ta, tb);
          const int e2 = cad::math::orient3d(p, q, tb, tc);
          const int e3 = cad::math::orient3d(p, q, tc, ta);
          const bool any_above = (e1 > 0) || (e2 > 0) || (e3 > 0);
          const bool any_below = (e1 < 0) || (e2 < 0) || (e3 < 0);
          if (any_above && any_below) continue;
          const int zeros = (e1 == 0 ? 1 : 0) + (e2 == 0 ? 1 : 0) + (e3 == 0 ? 1 : 0);
          if (zeros == 0) {
            hits += 1;
            continue;
          }
          if (zeros >= 2) return stop(PointsError::edge_meets_edge);
          std::uint32_t ia = tri[0];
          std::uint32_t ib = tri[1];
          if (e2 == 0) {
            ia = tri[1];
            ib = tri[2];
          } else if (e3 == 0) {
            ia = tri[2];
            ib = tri[0];
          }
          std::uint32_t lo = m.point_vertex[ia].index;
          std::uint32_t hi = m.point_vertex[ib].index;
          if (hi < lo) std::swap(lo, hi);
          if (live.count(std::make_pair(lo, hi)) != 0) return stop(PointsError::edge_meets_edge);
          diag = true;
        }

        const int total = hits + (diag ? 1 : 0);
        if (total >= 2) return stop(PointsError::bent_face);
        if (total == 1) {
          const cad::geom::Plane& pl = y.planes[cad::topo::at(y, fh).surface.index];
          const double dp = cad::geom::signed_distance(pl, p);
          const double dq = cad::geom::signed_distance(pl, q);
          const double t = dp / (dp - dq);
          res.crossings.push_back(Crossing{w, e, fh, p + (q - p) * t, t});
        }
      }
    }
  }
  return res;
}

}  // namespace cad::ops
