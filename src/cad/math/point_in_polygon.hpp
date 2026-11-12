// point_in_polygon.hpp — exact classification of a 2D point against a closed polygon: outside,
// on the boundary or inside.
//
// What this is for. A plate's holes have to be checked against its outer profile — every hole vertex
// strictly inside the profile, and no hole inside another hole — which is this question asked of each
// vertex. Later the sketch regions and the face classification ask the same question. The polygon is
// the vertex list of a closed polyline, as in cad/math/polygon2.hpp: edge k runs from p[k] to
// p[(k + 1) % n], so the closing edge is implied by the list and never stored.
//
// The winding number. w counts the edges the horizontal ray from q towards +x crosses, +1 for a
// crossing of an upward edge and -1 for a downward one; q is inside when w is not 0. For a simple
// polygon that is the same answer as an even-odd crossing count, and the winding number is what is
// used rather than even-odd for two reasons: a polygon that crosses itself still has a defined answer
// (a point is inside where the polygon winds around it a non-zero number of times, so the centre of a
// pentagram, wound twice, is inside), and non-zero winding is the definition of "inside" used for
// oriented loops, where a hole loop runs opposite the outer one.
//
// Why the answer does not depend on p's orientation. Upward and downward crossings are counted with
// opposite signs, and reversing p flips both an edge's direction and the sign of its orientation, so
// every contribution keeps its value and w changes sign: a point is inside exactly where w is nonzero
// either way.
//
// The half-open rule on y. An edge is counted only on the half-open stretch of y that runs from its
// lower end (inclusive) to its upper end (exclusive): upward when a.y <= q.y < b.y, downward when
// b.y <= q.y < a.y. That is what makes a ray test need no special case for vertices. Where the polygon
// passes through a vertex, exactly one of the two edges meeting there owns the vertex's height — the one
// whose lower end is the vertex — so the ray is counted once there. At a local extremum the height
// belongs to neither edge (a local maximum: both stretches end at it) or to both (a local minimum: the
// two edges run up from it, and their +1 and -1 cancel), so a touch contributes 0. A horizontal edge has
// an empty stretch — its two ends have equal y — and is never counted.
//
// Why the boundary test comes first in each iteration. A point on an edge has o == 0 for that edge, and
// neither winding rule fires on o == 0, so the edge it lies on contributes nothing and whatever winding
// the rest of the polygon gives decides the answer — which is not what "on the boundary" means. A point
// on an edge, a vertex included since `between` is inclusive, must be reported as boundary, so each
// iteration returns boundary before any winding is summed.
//
// Why the answer is exact (docs/decisions/D-003 item 3). The only geometric test is the sign of
// `orient2d` (cad/math/predicates.hpp), which is exact, and everything else compares the input
// coordinates with `<`: the two y comparisons and `detail::between` (cad/math/segment2.hpp), which is
// two lexicographic comparisons. No intersection point is computed and there is no tolerance, so no
// rounding can move an outcome: a query point one ulp off an edge's line is not on its boundary.
//
// Why n < 3 needs no special case. The loop is over edges of the implied closing polygon, so an empty
// list runs no edge and gives outside; a 1-point list has the single degenerate edge p[0] to p[0],
// which is boundary at that point and contributes no winding; a 2-point list has the same segment
// twice in opposite directions, whose contributions cancel, so it is boundary on the segment and
// outside elsewhere.
//
// Complexity: O(n) `orient2d` calls and O(1) extra space, worst case; a boundary point returns early.
// No allocation.
//
// Thread safety: reads its arguments only, so it is safe to call concurrently on distinct polygons and
// points.
//
// Coordinates must be finite and inside `orient2d`'s valid range (cad/math/predicates.hpp); NaN or
// infinite coordinates give a meaningless classification.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/predicates.hpp"
#include "cad/math/segment2.hpp"

namespace cad::math {

// Where a point is relative to a closed polygon.
enum class Containment : std::uint8_t {
  outside,
  boundary,  // on an edge (vertices included)
  inside,
};

// Where q is relative to the closed polygon p (edge k from p[k] to p[(k + 1) % n], n = p.size()), by
// the winding-number rule described in this file's header. The boundary of an edge wins over the
// winding sum. n = 0 gives outside; n = 1 or 2 give boundary on the points or segment and outside
// elsewhere. Exact: no tolerance, and no arithmetic beyond `orient2d`'s.
inline Containment point_in_polygon(const std::vector<Point2>& p, Point2 q) noexcept {
  const std::size_t n = p.size();
  int w = 0;
  for (std::size_t k = 0; k < n; ++k) {
    const Point2 a = p[k];
    const Point2 b = p[(k + 1) % n];
    const int o = orient2d(a, b, q);
    if (o == 0 && detail::between(a, b, q)) {
      return Containment::boundary;
    }
    if (a.y <= q.y) {
      if (b.y > q.y && o > 0) {
        w = w + 1;
      }
    } else {
      if (b.y <= q.y && o < 0) {
        w = w - 1;
      }
    }
  }
  return w != 0 ? Containment::inside : Containment::outside;
}

}  // namespace cad::math
