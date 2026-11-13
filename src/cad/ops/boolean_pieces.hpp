// boolean_pieces.hpp — `boolean_pieces`: every live face of body a and of body b cut into pieces by the
// segments that lie on it (T-115, step 3 of docs/algorithms/booleans.md "Method" and "Phase 1"). The
// cutting itself is cad::math::split_polygon (T-110); this header builds its input for each face and
// collects its output, so every piece comes back as rings of global point ids.
//
// The global point ids. a's vertex k is id k, b's vertex k is id a.vertices.size() + k, and crossing i
// is id a.vertices.size() + b.vertices.size() + i. Every vertex gets an id, live or dead: the offset
// arithmetic then stays fixed and one table holds both bodies and the crossings, so a piece of one face
// and a piece of a face of the other body that meet along a segment name that meeting with the same ids
// exactly (docs/algorithms/booleans.md, "Exactness"). A dead vertex is simply never used.
//
// Why the crossings go into the rings in coedge direction. A ring is walked coedge by coedge, and each
// coedge contributes its start vertex and then the crossings on its edge in the order that coedge runs
// them — ascending t when the coedge is not reversed (it runs v0 -> v1, the direction t is measured in),
// descending when it is. The neighbouring face walks the same edge the other way, so it puts in the same
// ids in the reverse order; the pieces of both faces therefore still share every edge exactly and the
// surface of the boolean still closes.
//
// Why the frame negates v for a reversed face. A plane's frame is right-handed about its normal and a
// face's outer ring runs anticlockwise about the face's outward normal, which is the plane's normal
// negated when the face is reversed. Negating v mirrors the frame, so in it every outer ring runs
// anticlockwise — the orientation split_polygon requires for rings[0].
//
// Why same_t is checked for every edge before any face is cut: one bad input gives one error, the same
// error whichever face would have been reached first (D-004).
//
// The errors. same_t: two crossings of one edge have the same t, reported with the body (`which`) and
// the edge. split_failed: split_polygon refused a face, reported with the body, the face and its reason.
// On either, points and faces are empty.
//
// The order. faces holds a's live faces in index order, then b's, and each face's pieces come in
// split_polygon's order. That order is part of the result (D-004).
//
// Cost: O(F * P) for F faces and P points — step 3c projects every point for every face — plus the
// split_polygon costs.
//
// Thread safety: reads its arguments only, so concurrent calls on one pair of const bodies are safe.
//
// Only <algorithm>, <array>, <cstddef>, <cstdint>, <map>, <utility>, <vector>, "cad/geom/plane.hpp",
// "cad/math/point2.hpp", "cad/math/point3.hpp", "cad/math/split_polygon.hpp", "cad/math/vec3.hpp",
// "cad/ops/boolean_points.hpp", "cad/ops/boolean_segments.hpp" and "cad/topo/body.hpp".
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/split_polygon.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/boolean_points.hpp"
#include "cad/ops/boolean_segments.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// The pieces of one face: which == 0 for a face of a, 1 for a face of b. Each piece's rings are global
// point ids (see boolean_pieces), rings[0] its outer ring, then its holes.
struct FacePieces {
  std::uint8_t which = 0;
  cad::topo::FaceId face{};
  std::vector<cad::math::Piece> pieces;
};

// Why boolean_pieces stopped. none on success.
enum class PiecesError : std::uint8_t {
  none,
  same_t,        // two crossings on one edge have the same t (which, edge)
  split_failed,  // split_polygon refused a face (which, face, split = its reason)
};

// On success error == none, points is the global point table and faces the pieces of every live face of
// a in index order, then of b. Otherwise points and faces are empty and which, edge (same_t), face and
// split (split_failed) say where.
struct PiecesResult {
  PiecesError error = PiecesError::none;
  std::vector<cad::math::Point3> points;
  std::vector<FacePieces> faces;
  std::uint8_t which = 0;
  cad::topo::EdgeId edge{};
  cad::topo::FaceId face{};
  cad::math::SplitError split = cad::math::SplitError::none;
};

namespace detail {

// p in the 2D frame of plane pl: u = dot(p - pl.origin, pl.x_dir), v = dot(p - pl.origin, pl.y_dir),
// and v negated when the face is reversed. The plane's frame is right-handed about its normal and a
// face's outer ring runs anticlockwise about the face's outward normal (the plane's normal, negated for
// a reversed face), so in this frame every outer ring runs anticlockwise, as split_polygon requires.
inline cad::math::Point2 in_frame(const cad::geom::Plane& pl, bool reversed,
                                  cad::math::Point3 p) noexcept {
  const cad::math::Vec3 d = p - pl.origin;
  const double u = cad::math::dot(d, pl.x_dir);
  const double v = cad::math::dot(d, pl.y_dir);
  return cad::math::Point2{u, reversed ? -v : v};
}

}  // namespace detail

// Every live face of a and of b cut by the segments on it.
// Preconditions: crossings is boolean_points(a, b).crossings and segments is
// boolean_segments(a, b, crossings).segments (or lists with the same meaning); every live face has a
// plane. Not checked.
// Steps:
//   1. points: the point of every vertex of a in index order (live or dead), then of b, then every
//      crossing's point in list order.
//   2. Crossings per edge: for each body (which 0, then 1), a std::map from edge index to the list of
//      pairs (t, crossing index) of its crossings, sorted ascending (std::sort). In which order, then
//      ascending edge index: two consecutive t that are not strictly increasing (!(t_k < t_k+1)) is
//      same_t with that which and edge. All of step 2 runs before any face is cut.
//   3. For which = 0 (x = a, id offset 0), then which = 1 (x = b, offset a.vertices.size()), for each
//      live face f of x in index order:
//      a. rings: for each loop of f in list order (first_loop, then next), starting at the loop's
//         first coedge and following next: offset + start(x, c).index, then the ids of the crossings on
//         c's edge (ascending t if !c.reversed, descending if c.reversed).
//      b. segs: for each segment in list order whose face on this body is f (s.fa for which 0, s.fb for
//         which 1): {c0 + s.p0, c0 + s.p1}, with c0 = a.vertices.size() + b.vertices.size().
//      c. pts: detail::in_frame(the face's plane, f.reversed, p) for every p in points, in order.
//      d. split_polygon(pts, rings, segs); on error: split_failed with which, f and its error.
//         Otherwise append FacePieces{which, f, its pieces}.
//   The first error returns at once, with points and faces empty.
// The order (faces of a, then of b, in index order; pieces in split_polygon's order) is part of the
// result (D-004).
// Cost: O(F * P) for F faces and P points (step 3c projects every point for every face), plus the
// split_polygon costs. Thread safety: reads its arguments only.
inline PiecesResult boolean_pieces(const cad::topo::Body& a, const cad::topo::Body& b,
                                   const std::vector<Crossing>& crossings,
                                   const std::vector<Segment>& segments) {
  PiecesResult res;
  const std::size_t na = a.vertices.size();
  const std::size_t nb = b.vertices.size();
  const std::uint32_t c0 = static_cast<std::uint32_t>(na + nb);

  // Step 1: a's vertices, then b's, then every crossing point.
  for (const cad::topo::Vertex& v : a.vertices) res.points.push_back(v.point);
  for (const cad::topo::Vertex& v : b.vertices) res.points.push_back(v.point);
  for (const Crossing& c : crossings) res.points.push_back(c.point);

  // Step 2: per body and edge, the crossings sorted by ascending t; every t distinct.
  std::map<std::uint32_t, std::vector<std::pair<double, std::uint32_t>>> per_edge[2];
  for (std::size_t i = 0; i < crossings.size(); ++i) {
    const Crossing& c = crossings[i];
    per_edge[c.which][c.edge.index].push_back(
        std::make_pair(c.t, static_cast<std::uint32_t>(i)));
  }
  for (std::uint8_t which = 0; which < 2; ++which) {
    for (auto& kv : per_edge[which]) {
      std::vector<std::pair<double, std::uint32_t>>& list = kv.second;
      std::sort(list.begin(), list.end(),
                [](const std::pair<double, std::uint32_t>& lhs,
                   const std::pair<double, std::uint32_t>& rhs) {
                  if (lhs.first < rhs.first) return true;
                  if (rhs.first < lhs.first) return false;
                  return lhs.second < rhs.second;
                });
      for (std::size_t k = 1; k < list.size(); ++k) {
        if (!(list[k - 1].first < list[k].first)) {
          res.error = PiecesError::same_t;
          res.which = which;
          res.edge = cad::topo::make_handle<cad::topo::EdgeTag>(kv.first);
          res.points.clear();
          return res;
        }
      }
    }
  }

  // Step 3: every live face, a's first and in index order, cut by the segments on it.
  for (int which = 0; which < 2; ++which) {
    const cad::topo::Body& x = which == 0 ? a : b;
    const std::uint32_t off = which == 0 ? 0u : static_cast<std::uint32_t>(na);
    for (std::size_t fi = 0; fi < x.faces.size(); ++fi) {
      const cad::topo::Face& f = x.faces[fi];
      if (!f.alive) continue;
      const cad::topo::FaceId fh = cad::topo::make_handle<cad::topo::FaceTag>(fi);

      // a. the face's rings with the crossings on their edges put in, in coedge direction.
      std::vector<std::vector<std::uint32_t>> rings;
      for (cad::topo::LoopId li = f.first_loop; li.valid(); li = cad::topo::at(x, li).next) {
        const cad::topo::Loop& lp = cad::topo::at(x, li);
        if (!lp.first.valid()) continue;
        std::vector<std::uint32_t> ring;
        const cad::topo::CoedgeId first = lp.first;
        cad::topo::CoedgeId ci = first;
        for (;;) {
          const cad::topo::Coedge& c = cad::topo::at(x, ci);
          ring.push_back(off + cad::topo::start(x, ci).index);
          const auto it = per_edge[which].find(c.edge.index);
          if (it != per_edge[which].end()) {
            const std::vector<std::pair<double, std::uint32_t>>& list = it->second;
            for (std::size_t k = 0; k < list.size(); ++k) {
              const std::size_t j = c.reversed ? (list.size() - 1 - k) : k;
              ring.push_back(c0 + list[j].second);
            }
          }
          ci = c.next;
          if (!ci.valid() || ci == first) break;
        }
        rings.push_back(std::move(ring));
      }

      // b. the segments on this face, as crossing ids.
      std::vector<std::array<std::uint32_t, 2>> segs;
      for (const Segment& s : segments) {
        const cad::topo::FaceId sf = which == 0 ? s.fa : s.fb;
        if (sf != fh) continue;
        segs.push_back(std::array<std::uint32_t, 2>{c0 + s.p0, c0 + s.p1});
      }

      // c. every point of the global table in this face's frame.
      const cad::geom::Plane& pl = x.planes[f.surface.index];
      std::vector<cad::math::Point2> pts;
      pts.reserve(res.points.size());
      for (const cad::math::Point3& p : res.points) {
        pts.push_back(detail::in_frame(pl, f.reversed, p));
      }

      // d. the split.
      cad::math::SplitResult sp = cad::math::split_polygon(pts, rings, segs);
      if (sp.error != cad::math::SplitError::none) {
        res.error = PiecesError::split_failed;
        res.which = static_cast<std::uint8_t>(which);
        res.face = fh;
        res.split = sp.error;
        res.points.clear();
        res.faces.clear();
        return res;
      }
      FacePieces fp;
      fp.which = static_cast<std::uint8_t>(which);
      fp.face = fh;
      fp.pieces = std::move(sp.pieces);
      res.faces.push_back(std::move(fp));
    }
  }
  return res;
}

}  // namespace cad::ops
