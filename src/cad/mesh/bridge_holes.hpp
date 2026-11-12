// bridge_holes.hpp — join a polygon's holes to its outer boundary by bridges, giving the one ring of
// indices that `ear_clip` (cad/mesh/ear_clip.hpp, T-087) triangulates.
// The next task meshes a face with holes: project its loops to 2D, bridge them here, look the points
// up and ear-clip the ring. Nothing else uses this yet.
//
// What a bridge is, and why one ring is needed. `ear_clip` triangulates a single ring: a closed walk of
// points. A hole is a second, inner closed walk, so it has to be cut into the outer ring. A bridge is a
// segment from a hole vertex M to a ring vertex V that is walked both ways: the ring runs to V, along
// the bridge to M, clockwise once around the hole back to M, back along the bridge to V, and on around
// the ring. So the ring reads ..., V, M, (the hole's ring from M back to M), V, ...: M and V each appear
// twice, at the same coordinates, the bridge segment is traversed twice in opposite directions, and the
// result is one ring that runs anticlockwise around the outside and clockwise around each hole. The
// bridge has to cross and touch nothing: it is cut and re-travelled, so where it crosses the boundary
// the ring would self-intersect and the triangles would not tile the region.
//
// Index scheme. The result holds indices, not points. Index i < outer.size() means outer[i]; after that
// come the holes in the order given: hole j's vertex k has index
// outer.size() + (sizes of holes 0 .. j-1) + k. The caller keeps outer and the holes concatenated the
// same way and looks the ring up in that array.
//
// The rule, fixed so the same input always gives the same ring (docs/decisions/D-004).
// 1. Each hole's M is its first vertex with the largest x: start at position 0, move to k when
//    x(m) < x(k).
//    Why the largest x: the current M is right of every point of the holes still to come, so a ray from
//    M to the right meets only the current ring. That ray has to leave the region through the ring, so
//    for valid input some ring vertex passes the tests below and a clear vertex always exists.
// 2. Holes are bridged in order of M.x, largest first; equal M.x in hole index order (std::stable_sort
//    with the comparison x(M of b) < x(M of a)).
// 3. The ring starts as 0 .. outer.size()-1. For the current hole, with m = ring size, each position
//    k = 0 .. m-1 with V = the point at ring[k] is a candidate when both hold:
//    a. M is strictly inside the wedge at k: with P = point at ring[(k + m - 1) % m] and
//       N = point at ring[(k + 1) % m], l1 = orient2d(P, V, M) > 0 and l2 = orient2d(V, N, M) > 0; if
//       orient2d(P, V, N) > 0 the test is l1 && l2, otherwise l1 || l2.
//       Why the wedge: a vertex can appear several times in the ring once bridges use it, and the copies
//       have different wedges; only the copy whose wedge holds M has the region on that side, so only
//       there does a bridge to V stay in the region. The same test keeps the bridge inside the region at
//       V, entering V between its two ring neighbours rather than along the outside.
//    b. The segment M-V is clear: for every edge (A, B) of the current ring (A = point at ring[t],
//       B = point at ring[(t + 1) % m], t = 0 .. m-1) and every edge (A, B) of every hole not yet
//       bridged, including the current one (A = vertex t, B = vertex (t + 1) % size), it skips the edge
//       when A or B has the same coordinates as M or V, and otherwise requires
//       classify_segments(M, V, A, B) == None.
//       Why edges touching M or V are skipped: such an edge meets the bridge only at its end, which is
//       allowed — the bridge starts at M and ends at V. An edge collinear with the bridge would run
//       along it, but then a vertex of it lies on the bridge, and that is caught by another edge's test.
//       Why the unbridged holes, including the current one, are tested along with the ring: a hole that
//       is already bridged has its boundary in the ring, so the ring test already keeps the bridge out
//       of it, while the holes still to come are not in the ring yet and have to be checked directly.
//       That leaves every bridge out of every hole.
// 4. Among the candidates pick the one with the smallest d = dx * dx + dy * dy (dx = M.x - V.x,
//    dy = M.y - V.y, computed in that order); on equal d the lowest position k. No candidate gives
//    std::nullopt.
//    Why nearest: the nearest clear candidate keeps bridges short, and short bridges are unlikely to be
//    crossed by the bridges that follow. The tie rule makes the choice unique.
// 5. Insert after position k: M's index, then the hole's indices from the position after M onward,
//    wrapping, up to and including M's index again, then ring[k] again. That adds hole size + 2.
//
// Exactness. orient2d, classify_segments and the coordinate comparisons decide everything, and all
// three are exact (cad/math/predicates.hpp, cad/math/segment2.hpp): no tolerance appears here. d is
// computed from rounded doubles but is used only to order candidates, and it is computed the same way
// on every build (docs/decisions/D-004).
//
// Precondition: outer is an anticlockwise simple polygon; each hole is a clockwise simple polygon
// strictly inside outer, and no two holes touch. No holes gives 0 .. n-1.
// Out of contract, outer.size() < 3, some hole having fewer than 3 vertices, or finding no bridge for
// some hole gives std::nullopt.
//
// Complexity: O(H * m * (m + total hole vertices)) for H holes, the clear test scanning the ring and
// the unbridged holes for every candidate position. Allocates the result and the work arrays.
//
// Thread safety: reads its arguments only, so it is safe to call concurrently on shared read-only
// input.
#pragma once

#include <algorithm>
#include <cstddef>
#include <optional>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/predicates.hpp"
#include "cad/math/segment2.hpp"

namespace cad::mesh {

namespace detail {

// Whether u and v are the same point. Exact, no tolerance: written with `cad::math::lex_less` because
// the build uses -Wfloat-equal (as in cad/math/segment2.hpp).
inline bool same_coords(cad::math::Point2 u, cad::math::Point2 v) noexcept {
  return !cad::math::lex_less(u, v) && !cad::math::lex_less(v, u);
}

// Whether the closed segment [M, V] meets nothing it may not.
// In: pts, every point of the region indexed as `bridge_holes` indexes them; ring, the ring built so
// far; holes and base, the holes and the index of each hole's vertex 0; bridged[j], nonzero when hole j
// has already been joined to the ring; M, the hole vertex the bridge starts at; V, the ring vertex it
// ends at.
// Out: true when every edge of the ring and every edge of every hole not yet bridged either has an end
// at the same coordinates as M or V — an edge meeting the bridge only at its end — or is classified
// None against [M, V]. An edge collinear with the bridge and running along it leaves a vertex on it,
// which another edge's test catches.
// Exact: `classify_segments` and `same_coords` only. Reads its arguments; allocates nothing.
inline bool bridge_is_clear(const std::vector<cad::math::Point2>& pts, const std::vector<std::size_t>& ring,
                            const std::vector<std::vector<cad::math::Point2>>& holes,
                            const std::vector<std::size_t>& base, const std::vector<char>& bridged,
                            cad::math::Point2 M, cad::math::Point2 V) noexcept {
  const std::size_t m = ring.size();
  for (std::size_t t = 0; t < m; ++t) {
    const cad::math::Point2 A = pts[ring[t]];
    const cad::math::Point2 B = pts[ring[(t + 1) % m]];
    if (same_coords(A, M) || same_coords(A, V) || same_coords(B, M) || same_coords(B, V)) {
      continue;
    }
    if (cad::math::classify_segments(M, V, A, B) != cad::math::SegmentIntersection::None) {
      return false;
    }
  }
  for (std::size_t j = 0; j < holes.size(); ++j) {
    if (bridged[j] != 0) {
      continue;
    }
    const std::size_t hs = holes[j].size();
    for (std::size_t t = 0; t < hs; ++t) {
      const cad::math::Point2 A = pts[base[j] + t];
      const cad::math::Point2 B = pts[base[j] + (t + 1) % hs];
      if (same_coords(A, M) || same_coords(A, V) || same_coords(B, M) || same_coords(B, V)) {
        continue;
      }
      if (cad::math::classify_segments(M, V, A, B) != cad::math::SegmentIntersection::None) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace detail

// One ring of indices for a polygon with holes: each hole joined to the outer boundary by a bridge.
// In: outer, an anticlockwise simple polygon; holes, each a clockwise simple polygon strictly inside
// outer, no two holes touching. Index i < outer.size() means outer[i]; after that come the holes in the
// order given: hole j's vertex k has index outer.size() + (sizes of holes 0 .. j-1) + k.
// Out: the ring, or std::nullopt when outer.size() < 3, some hole has fewer than 3 vertices, or no
// bridge is found for some hole (only for input outside the precondition). No holes: 0 .. n-1.
// The rule is the one in the file header, step by step: each hole's M, the holes in order of M.x, the
// wedge and clear tests for every ring position, the nearest candidate with the lowest position
// breaking ties, and the insertion after the chosen position.
// Exact: orient2d, classify_segments and the coordinate comparisons decide everything; d orders the
// candidates only, and is computed the same way on every build. Reads its arguments only; allocates the
// result and the work arrays.
inline std::optional<std::vector<std::size_t>> bridge_holes(
    const std::vector<cad::math::Point2>& outer, const std::vector<std::vector<cad::math::Point2>>& holes) {
  using cad::math::Point2;

  if (outer.size() < 3) {
    return std::nullopt;
  }
  for (const std::vector<Point2>& h : holes) {
    if (h.size() < 3) {
      return std::nullopt;
    }
  }

  // Every point, indexed the way the result indexes them.
  std::vector<Point2> pts = outer;
  std::vector<std::size_t> base(holes.size());
  for (std::size_t j = 0; j < holes.size(); ++j) {
    base[j] = pts.size();
    pts.insert(pts.end(), holes[j].begin(), holes[j].end());
  }

  // Step 1: M, each hole's first vertex with the largest x.
  std::vector<std::size_t> mpos(holes.size(), 0);
  for (std::size_t j = 0; j < holes.size(); ++j) {
    for (std::size_t k = 1; k < holes[j].size(); ++k) {
      if (pts[base[j] + mpos[j]].x < pts[base[j] + k].x) {
        mpos[j] = k;
      }
    }
  }

  // Step 2: the holes in order of M.x, largest first, equal M.x in hole index order.
  std::vector<std::size_t> order(holes.size());
  for (std::size_t j = 0; j < holes.size(); ++j) {
    order[j] = j;
  }
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return pts[base[b] + mpos[b]].x < pts[base[a] + mpos[a]].x;
  });

  // Step 3: the ring, growing by one hole at a time.
  std::vector<std::size_t> ring(outer.size());
  for (std::size_t k = 0; k < outer.size(); ++k) {
    ring[k] = k;
  }
  std::vector<char> bridged(holes.size(), 0);

  for (const std::size_t j : order) {
    const std::size_t hs = holes[j].size();
    const std::size_t mi = base[j] + mpos[j];
    const Point2 M = pts[mi];
    const std::size_t m = ring.size();
    std::size_t best = m;  // ring position of the chosen vertex; m while no candidate yet
    double best_d = 0.0;
    for (std::size_t k = 0; k < m; ++k) {
      const Point2 V = pts[ring[k]];
      const Point2 P = pts[ring[(k + m - 1) % m]];
      const Point2 N = pts[ring[(k + 1) % m]];
      const bool l1 = cad::math::orient2d(P, V, M) > 0;
      const bool l2 = cad::math::orient2d(V, N, M) > 0;
      if (!(cad::math::orient2d(P, V, N) > 0 ? (l1 && l2) : (l1 || l2))) {
        continue;
      }
      if (!detail::bridge_is_clear(pts, ring, holes, base, bridged, M, V)) {
        continue;
      }
      // Step 4: nearest wins, the lowest position breaking a tie.
      const double dx = M.x - V.x;
      const double dy = M.y - V.y;
      const double d = dx * dx + dy * dy;
      if (best == m || d < best_d) {
        best = k;
        best_d = d;
      }
    }
    if (best == m) {
      return std::nullopt;
    }

    // Step 5: M, the hole's ring from after M back to M, then V again.
    std::vector<std::size_t> add;
    add.reserve(hs + 2);
    add.push_back(mi);
    for (std::size_t t = 1; t <= hs; ++t) {
      add.push_back(base[j] + (mpos[j] + t) % hs);
    }
    add.push_back(ring[best]);
    ring.insert(ring.begin() + static_cast<std::ptrdiff_t>(best + 1), add.begin(), add.end());
    bridged[j] = 1;
  }

  return ring;
}

}  // namespace cad::mesh
