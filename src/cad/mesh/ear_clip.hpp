// ear_clip.hpp — triangulation of one anticlockwise 2D polygon by ear clipping — simple, or simple
// with its holes joined to the outer boundary by bridges — for tessellating a planar face before it
// goes to the display or to an STL/3MF export (SPEC §13).
// A later task projects each planar face of a body onto its plane, triangulates that ring here and
// writes the triangles out; nothing else uses this yet.
//
// What an ear is. With the ring r of vertices still to be triangulated and b a vertex of it, a = r's
// predecessor of b and c = r's successor, the corner a-b-c is an ear when b is strictly convex —
// `orient2d`(p[a], p[b], p[c]) > 0 — and no other remaining vertex lies in the closed triangle a-b-c.
// Clipping the ear emits the triangle a-b-c and removes b, leaving a simple polygon with one vertex
// fewer and the same interior, because the diagonal a-c lies inside the corner at b.
//
// Why a tip always exists. By the two-ears theorem every simple polygon with more than three vertices
// has at least two ears, so while more than three vertices remain the scan finds a tip and the loop
// always shrinks the ring; the clip of one ear leaves a simple polygon, so the next round has a tip
// too. A tip is strictly convex by the first test, so a vertex on a straight run — three collinear
// points in a row, which `cad::math::is_simple` allows — gives 0 and is never clipped as a tip. It
// stays in the ring and is used as a corner of the triangles on either side of it.
//
// Why the containment test is closed. A vertex q on the diagonal a-c would make the new edge a-c
// touch the boundary without crossing it, which is not a triangulation, so `>= 0` counts and the ear
// is rejected. A vertex on the open segments a-b or b-c cannot happen in a simple polygon: those are
// polygon edges, and any other vertex on one is an edge touching another edge.
//
// What a bridged polygon is. A polygon whose holes have been joined to its outer boundary by bridges.
// A bridge is a cut from a hole vertex M to a boundary vertex V, walked both ways, so the ring reads
// ..., V, M, (the hole's ring), M, V, ...: M and V each appear twice, at the same coordinates. The ring
// runs anticlockwise around the outside and clockwise around each hole, and the bridge segment M-V
// crosses and touches nothing else. Such a ring is not simple.
//
// Why a point at a corner's coordinates is skipped. Without the skip, the repeated points of a bridged
// ring block every ear. If q is the second copy of a, then `orient2d`(p[a], p[b], p[q]) = 0,
// `orient2d`(p[b], p[c], p[q]) = `orient2d`(p[a], p[b], p[c]) > 0 and `orient2d`(p[c], p[a], p[q]) = 0,
// so the closed test always counts it and no vertex is ever an ear. The loop over j therefore skips q
// when p[q] has the same coordinates as p[a], p[b] or p[c]. That is safe because such a q is that
// corner itself — the same location, reached along the other side of a bridge — not another vertex of
// the region, and the triangle cannot contain it: it holds that location as its own corner, which the
// test never asks about, a, b and c having already been skipped by position. For a simple polygon no
// two vertices share coordinates, so the skip never fires there and the triangles are exactly the ones
// this rule gave before the skip existed. The comparison is exact — `detail::same_point` compares both
// coordinates with `<` only, no tolerance — so it adds no new approximate test to the file.
//
// Why a clipped tip never lies in a later triangle. The tip b is strictly on one side of the directed
// diagonal a-c — `orient2d`(p[a], p[c], p[b]) = -`orient2d`(p[a], p[b], p[c]) < 0 — while every vertex
// that stays is on the other side or on the diagonal, because the ear was the only part of the ring
// across it. Every later triangle has its corners among those vertices, so it lies wholly in that
// closed half-plane and b, being strictly outside it, is inside none of them.
//
// Why the scan continues after the last ear. After clipping at position i the next round starts at the
// vertex that followed b rather than at 0: the vertices before it were just tested and failed, and
// clipping one ear only changes the corner at the two vertices next to the new diagonal, so restarting
// at 0 would repeat tests that just failed. The start rule is part of the output — which ear a
// polygon yields first differs from the restart-at-0 rule — so it is fixed here, and the same polygon
// always gives the same triangles (docs/decisions/D-004).
//
// Why the result is exact. The only geometric question asked is the sign of `orient2d`
// ("cad/math/predicates.hpp"), computed with expansion arithmetic. There is no tolerance and no
// computed point, so the answer does not depend on the build or the rounding of any intermediate.
//
// Precondition: p is simple (`cad::math::is_simple`, cad/math/polygon2.hpp) and anticlockwise (positive
// area), or p is a simple polygon with holes joined into one ring by bridges as described above, the
// total area positive in both cases. For a simple polygon an ear always exists and the result is a
// triangulation: n - 2 anticlockwise triangles of nonzero area whose corners are polygon vertices and
// which tile the polygon. For a bridged ring the same rule is applied, and the tests
// (tests/unit/mesh/ear_clip_bridged_test.cpp) check its output is a triangulation of the region. For
// other input the result is std::nullopt or some set of triangles; std::nullopt is guaranteed only when
// every remaining vertex fails the strict-convexity test, e.g. a clockwise convex polygon. NaN or
// infinite coordinates are outside `orient2d`'s contract and give a meaningless sign, so no answer.
//
// Complexity: O(n²) `orient2d` calls per round in the worst case — every remaining vertex tested
// against every candidate — and O(n³) overall; typical polygons need far fewer, because a scan stops
// at the first ear and the containment loop stops at the first vertex inside the triangle.
//
// Thread safety: reads its argument only and allocates the result and the index list it works on, so
// it is safe to call concurrently on distinct polygons and on shared read-only ones.
#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/predicates.hpp"

namespace cad::mesh {

// One triangle of a triangulation, as three indices into the polygon's points, in anticlockwise order.
struct TriIndex {
  std::size_t a = 0;
  std::size_t b = 0;
  std::size_t c = 0;
};

namespace detail {

// Whether u and v are the same point. Exact, with no tolerance: both coordinates are equal, each
// written without == because the build uses -Wfloat-equal (as in cad/math/segment2.hpp). A NaN
// coordinate is neither less nor greater, so it adds no difference and the answer rests on the other
// coordinate alone.
inline bool same_point(cad::math::Point2 u, cad::math::Point2 v) {
  return !(u.x < v.x || v.x < u.x || u.y < v.y || v.y < u.y);
}

}  // namespace detail

// The triangles of polygon p by ear clipping, or std::nullopt if no triangulation was found.
// In: p, the vertices of an anticlockwise (positive area) closed polygon, edge k from p[k] to
// p[(k + 1) % n], in that polygon's length units; n = p.size(). n < 3 gives std::nullopt. p is either
// simple (`cad::math::is_simple`) or a simple polygon with holes joined into one ring by bridges (see
// the file header); no other repeated points than the two copies a bridge leaves.
// Out: the n - 2 triangles listed below, or std::nullopt.
// Which triangles: the fixed rule, so the same polygon always gives the same answer (D-004). With
// r = the remaining indices, initially 0, 1, ..., n-1, start = 0 and out empty (reserved for n - 2),
// while r.size() > 3, with m = r.size(), scans s = 0 .. m-1 and stops at the first ear, where
// i = (start + s) % m, a = r[(i + m - 1) % m], b = r[i], c = r[(i + 1) % m], and b is an ear when
// `orient2d`(p[a], p[b], p[c]) > 0 and no q = r[j] (j = 0 .. m-1) other than a, b or c lies in the
// closed triangle a-b-c, meaning all of `orient2d`(p[a], p[b], p[q]), `orient2d`(p[b], p[c], p[q])
// and `orient2d`(p[c], p[a], p[q]) are >= 0. A q at the same coordinates as p[a], p[b] or p[c] is
// skipped before that test — the other copy of one of the triangle's own corners, which a bridged ring
// repeats — since it is that corner and not a vertex that could block the ear. On the first ear the
// triangle {a, b, c} goes on out, b is erased from r and start becomes i % r.size() — the position of
// the vertex that followed b. If no s gave an ear the answer is std::nullopt. Then, with three vertices
// left, an anticlockwise last triangle (`orient2d`(p[r[0]], p[r[1]], p[r[2]]) > 0) is appended and out
// returned; otherwise std::nullopt.
// Exact: `orient2d` and the coordinate comparisons of `detail::same_point` only, no tolerance. Reads p
// only; allocates the result and the index list.
inline std::optional<std::vector<TriIndex>> ear_clip(const std::vector<cad::math::Point2>& p) {
  const std::size_t n = p.size();
  if (n < 3) {
    return std::nullopt;
  }

  std::vector<std::size_t> r(n);
  for (std::size_t k = 0; k < n; ++k) {
    r[k] = k;
  }

  std::vector<TriIndex> out;
  out.reserve(n - 2);
  std::size_t start = 0;

  while (r.size() > 3) {
    const std::size_t m = r.size();
    std::size_t ear = m;  // position in r of the clipped tip; m while no ear has been found
    for (std::size_t s = 0; s < m; ++s) {
      const std::size_t i = (start + s) % m;
      const std::size_t ia = (i + m - 1) % m;
      const std::size_t ic = (i + 1) % m;
      const std::size_t a = r[ia];
      const std::size_t b = r[i];
      const std::size_t c = r[ic];
      if (cad::math::orient2d(p[a], p[b], p[c]) <= 0) {
        continue;  // reflex or a straight run: not strictly convex, so never a tip
      }
      bool holds_a_vertex = false;
      for (std::size_t j = 0; j < m; ++j) {
        if (j == ia || j == i || j == ic) {
          continue;
        }
        const std::size_t q = r[j];
        if (detail::same_point(p[q], p[a]) || detail::same_point(p[q], p[b]) ||
            detail::same_point(p[q], p[c])) {
          continue;  // the other copy of a corner, reached along a bridge; not a vertex to test
        }
        if (cad::math::orient2d(p[a], p[b], p[q]) >= 0 && cad::math::orient2d(p[b], p[c], p[q]) >= 0 &&
            cad::math::orient2d(p[c], p[a], p[q]) >= 0) {
          holds_a_vertex = true;
          break;
        }
      }
      if (holds_a_vertex) {
        continue;
      }
      out.push_back(TriIndex{a, b, c});
      r.erase(r.begin() + static_cast<std::ptrdiff_t>(i));
      start = i % r.size();  // r already lost b, so this is the vertex that followed it
      ear = i;
      break;
    }
    if (ear == m) {
      return std::nullopt;
    }
  }

  if (cad::math::orient2d(p[r[0]], p[r[1]], p[r[2]]) > 0) {
    out.push_back(TriIndex{r[0], r[1], r[2]});
    return out;
  }
  return std::nullopt;
}

}  // namespace cad::mesh
