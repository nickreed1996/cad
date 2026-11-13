// split_polygon: the pieces a polygon with holes is cut into by a set of segments. This is the
// boolean's face splitting (step 3 of docs/algorithms/booleans.md): each face of a body is split by
// the segments where the other body's faces cross it, and the pieces are then classified and kept or
// dropped. The same split will later be used on sketch regions.
//
// Input contract. pts holds the coordinates of every vertex id. rings[0] is the outer ring, the rest
// are holes; each ring has its interior on the left of its edges in the given order (the outer ring
// anticlockwise, the holes clockwise). Every segment lies inside the polygon, touches the rings only
// at its ends, and segments meet only at shared end ids. These conditions are not checked.
//
// Why ids. The caller has already inserted the segment ends into the rings where they lie on them, so
// pieces of the two bodies' faces share vertices exactly; no coordinate is created here.
//
// The walk. Each half-edge has the region it bounds on its left, and at a vertex the first half-edge
// clockwise from the direction we arrived from keeps that region on the left, so one walk traces the
// boundary of exactly one region and every half-edge is walked once.
//
// Why exact. The angular order at a vertex is decided by orient2d signs and lex_less only: no angles,
// no atan2, so the decision is exact and the same in every build (D-004). A cycle's orientation is
// read at its lexicographically smallest vertex: an extreme vertex of a simple cycle is convex, so
// the orient2d sign of its two neighbours there gives the cycle's orientation.
//
// Hole assignment. One vertex decides containment: a clockwise cycle bounds the outside of a separate
// group of edges, which shares no vertex with the cycles of the other groups, so a clockwise cycle is
// contained in exactly the anticlockwise cycles containing its first vertex.
//
// Output order. Pieces come in the order their outer cycles were discovered and holes in the order the
// clockwise cycles were discovered; discovery follows the input order of rings and segments, so the
// result depends only on the input (D-004).
//
// Errors. bad_id: an id >= pts.size(). dangling: the walk reached a vertex whose only way on is back
// along the same segment. orphan_hole: a clockwise cycle that no anticlockwise cycle contains. On
// error pieces is empty and at gives the offending id or vertex.
//
// Cost: O(H * d) for H half-edges and the largest number d of half-edges leaving one vertex, plus
// O(holes * outer cycles * ring size) for the hole assignment.
//
// Thread safety: a pure function of its arguments with no state, safe to call concurrently.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/predicates.hpp"
#include "cad/math/segment2.hpp"

namespace cad::math {

// One piece: rings[0] its outer ring (anticlockwise), then its holes (clockwise), as vertex ids.
struct Piece {
  std::vector<std::vector<std::uint32_t>> rings;
};

// Why the split failed. SplitResult::at gives where: the offending id for bad_id, the vertex reached
// for dangling, the first vertex of the cycle for orphan_hole.
enum class SplitError : std::uint8_t {
  none,
  bad_id,       // an id in a ring or a segment is >= pts.size() (at = that id)
  dangling,     // the walk reached a vertex whose only way on is back along the same segment (at = it)
  orphan_hole,  // a clockwise cycle that no anticlockwise cycle contains (at = its first vertex)
};

// On success error == none and pieces are the pieces; otherwise pieces is empty and at says where.
struct SplitResult {
  SplitError error = SplitError::none;
  std::vector<Piece> pieces;
  std::uint32_t at = 0;
};

namespace detail {

// One half-edge of the split plan, an id pair.
struct HalfEdge {
  std::uint32_t from, to;
};

// Where direction v->w lies, turning clockwise from the reference direction v->u: 0 when
// orient2d(v, u, w) < 0 (right of v->u: between 0 and 180 degrees clockwise), 2 when
// orient2d(v, u, w) > 0 (left: between 180 and 360), otherwise 3 when w is on the same side of v as u
// (lex_less(v, w) == lex_less(v, u): the same direction, 360 degrees) and 1 when on the other side
// (180 degrees). Exact: no angles are computed.
inline int turn_group(Point2 v, Point2 u, Point2 w) noexcept {
  const int o = orient2d(v, u, w);
  if (o < 0) return 0;
  if (o > 0) return 2;
  return (lex_less(v, w) == lex_less(v, u)) ? 3 : 1;
}

// True when v->w1 comes strictly before v->w2 turning clockwise from v->u: a smaller group first;
// within group 0 or 2, w1 first when orient2d(v, w1, w2) < 0; otherwise (same group 1 or 3) false, so
// two half-edges to the same point compare equal and the caller keeps the first in half-edge order.
inline bool cw_before(Point2 v, Point2 u, Point2 w1, Point2 w2) noexcept {
  const int g1 = turn_group(v, u, w1);
  const int g2 = turn_group(v, u, w2);
  if (g1 != g2) return g1 < g2;
  if (g1 == 0 || g1 == 2) return orient2d(v, w1, w2) < 0;
  return false;
}

// True when cycle c (vertex ids, cyclic) turns anticlockwise: with m the first index of the
// lexicographically smallest point (lex_less), orient2d(pts[c[m-1]], pts[c[m]], pts[c[m+1]]) > 0
// (indices mod c.size()). An empty cycle gives false.
inline bool ccw_cycle(const std::vector<Point2>& pts, const std::vector<std::uint32_t>& c) noexcept {
  if (c.empty()) return false;
  std::size_t m = 0;
  for (std::size_t i = 1; i < c.size(); ++i) {
    if (lex_less(pts[c[i]], pts[c[m]])) m = i;
  }
  const std::size_t n = c.size();
  const Point2 a = pts[c[(m + n - 1) % n]];
  const Point2 b = pts[c[m]];
  const Point2 d = pts[c[(m + 1) % n]];
  return orient2d(a, b, d) > 0;
}

}  // namespace detail

// The pieces of the polygon `rings` cut by `segments`.
// Inputs: pts, the coordinates of every vertex id; rings: rings[0] the outer ring (anticlockwise),
//   then holes (clockwise) — a valid polygon with holes (simple rings, holes strictly inside, pairwise
//   disjoint); segments: pairs of ids, each lying inside the polygon, touching the rings only at its
//   ends, and meeting other segments only at shared end ids. These conditions are not checked.
// Method: the ring edges in order and both directions of every segment become half-edges with the
//   region on their left; from each half-edge not yet used the walk turns to the first half-edge
//   clockwise from the direction it arrived from (detail::cw_before) until it returns; an
//   anticlockwise cycle is a piece's outer ring and a clockwise cycle is the hole of the innermost
//   anticlockwise cycle containing its first vertex.
// Returns: on success error == none and pieces, in the order their outer cycles were discovered, each
//   with its outer ring first and then its holes in discovery order; on failure error is bad_id,
//   dangling or orphan_hole, pieces is empty, and at is the offending id or vertex.
// Cost: O(H * d) for H half-edges and the largest number d of half-edges leaving one vertex, plus
//   O(holes * outer cycles * ring size) for the hole assignment.
// Thread safety: safe to call concurrently; no state besides the arguments.
inline SplitResult split_polygon(const std::vector<Point2>& pts,
                                 const std::vector<std::vector<std::uint32_t>>& rings,
                                 const std::vector<std::array<std::uint32_t, 2>>& segments) {
  SplitResult out;
  const std::size_t npoints = pts.size();

  // Step 1: the first id (rings in order, then segments) that is out of range.
  for (const std::vector<std::uint32_t>& ring : rings) {
    for (const std::uint32_t id : ring) {
      if (static_cast<std::size_t>(id) >= npoints) {
        out.error = SplitError::bad_id;
        out.at = id;
        return out;
      }
    }
  }
  for (const std::array<std::uint32_t, 2>& seg : segments) {
    for (const std::uint32_t id : seg) {
      if (static_cast<std::size_t>(id) >= npoints) {
        out.error = SplitError::bad_id;
        out.at = id;
        return out;
      }
    }
  }

  // Step 2: half-edges, ring edges first (interior on the left), then both directions of each segment.
  std::vector<detail::HalfEdge> hes;
  for (const std::vector<std::uint32_t>& ring : rings) {
    const std::size_t n = ring.size();
    for (std::size_t k = 0; k < n; ++k) {
      hes.push_back(detail::HalfEdge{ring[k], ring[(k + 1) % n]});
    }
  }
  for (const std::array<std::uint32_t, 2>& seg : segments) {
    hes.push_back(detail::HalfEdge{seg[0], seg[1]});
    hes.push_back(detail::HalfEdge{seg[1], seg[0]});
  }

  // Step 3: walk a cycle from every half-edge not yet used, always taking the first edge clockwise
  // from the direction we came from.
  std::vector<std::vector<std::uint32_t>> ccw_cycles;
  std::vector<std::vector<std::uint32_t>> cw_cycles;
  std::vector<char> used(hes.size(), 0);
  for (std::size_t h = 0; h < hes.size(); ++h) {
    if (used[h] != 0) continue;
    std::vector<std::uint32_t> cycle;
    std::size_t cur = h;
    for (;;) {
      used[cur] = 1;
      cycle.push_back(hes[cur].from);
      const std::uint32_t v = hes[cur].to;
      const std::uint32_t u = hes[cur].from;
      std::size_t best = hes.size();
      for (std::size_t j = 0; j < hes.size(); ++j) {
        if (hes[j].from != v) continue;
        if (best < hes.size() &&
            !detail::cw_before(pts[v], pts[u], pts[hes[j].to], pts[hes[best].to])) {
          continue;
        }
        best = j;
      }
      if (detail::turn_group(pts[v], pts[u], pts[hes[best].to]) == 3) {
        out.error = SplitError::dangling;
        out.at = v;
        out.pieces.clear();
        return out;
      }
      if (best == h) break;
      cur = best;
    }
    if (detail::ccw_cycle(pts, cycle)) {
      ccw_cycles.push_back(cycle);
    } else {
      cw_cycles.push_back(cycle);
    }
  }

  // Step 4: every anticlockwise cycle, in discovery order, is the outer ring of a piece.
  for (const std::vector<std::uint32_t>& cycle : ccw_cycles) {
    Piece piece;
    piece.rings.push_back(cycle);
    out.pieces.push_back(piece);
  }

  // Step 5: every clockwise cycle is the hole of the innermost anticlockwise cycle holding its
  // first vertex.
  const auto points_of = [&pts](const std::vector<std::uint32_t>& c) {
    std::vector<Point2> out_points;
    out_points.reserve(c.size());
    for (const std::uint32_t id : c) out_points.push_back(pts[id]);
    return out_points;
  };
  for (const std::vector<std::uint32_t>& cycle : cw_cycles) {
    const Point2 q = pts[cycle[0]];
    bool found = false;
    std::size_t inner = 0;
    for (std::size_t i = 0; i < ccw_cycles.size(); ++i) {
      if (point_in_polygon(points_of(ccw_cycles[i]), q) != Containment::inside) continue;
      if (!found) {
        inner = i;
        found = true;
        continue;
      }
      const Point2 qi = pts[ccw_cycles[i][0]];
      if (point_in_polygon(points_of(ccw_cycles[inner]), qi) == Containment::inside) inner = i;
    }
    if (!found) {
      out.error = SplitError::orphan_hole;
      out.at = cycle[0];
      out.pieces.clear();
      return out;
    }
    out.pieces[inner].rings.push_back(cycle);
  }

  return out;
}

}  // namespace cad::math
