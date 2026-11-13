// point_in_mesh.hpp — `point_in_mesh`: whether a point is inside, outside or on a closed triangle
// mesh (T-109, step 2 of docs/algorithms/booleans.md "Phase 1 data and tasks").
//
// What it is for. The boolean's classification step (docs/algorithms/booleans.md, step 4) asks of
// every piece of a face whether it lies inside the other body; it answers that by testing one point
// of the piece against that body's mesh. Any later point-in-solid question uses the same function.
//
// Why a crossing count. Take a segment from the point q to a point r beyond the whole mesh. It
// crosses the surface an odd number of times when q is inside the solid and an even number when q is
// outside, so the parity of the crossings decides and nothing else is needed: no plane through q, no
// winding number, no spatial index, just a sign test per triangle.
//
// Why the "on" test comes first. A point on the boundary has no inside/outside answer — the parity
// would return one of them by luck — and it makes the segment degenerate against every triangle
// through that point, because the segment then meets the triangle's plane exactly at q. So the
// triangles are tested for "q on the closed triangle" before any counting, and only the points that
// fail that test are counted.
//
// Why every decision is an exact sign. "On", "which side of the plane" and "does the segment meet
// the triangle" are all decided by `orient3d` and `orient2d` (cad/math/predicates3d.hpp,
// cad/math/predicates.hpp) on coordinates that are never recomputed: no rounded intersection
// parameter and no coordinate comparison takes part, so the same mesh and the same q always give the
// same answer. That matters because classification is topology: a boolean that keeps a piece that
// should have been dropped, or drops one that should have been kept, builds an invalid body.
//
// Why the far point is computed from s. r must be beyond every mesh point along the ray, or a
// crossing past r would be missed. s is 1 plus the largest coordinate difference between q and any
// mesh point, and each direction in `kRayDirections` has a component of magnitude exactly 1, so
// r = q + d * (4.0 * s) is farther from q along that axis than every mesh point. Exactness still
// holds with a computed r: r is computed once, its three coordinates are then used unchanged by
// every triangle and by every predicate, so the count is the exact crossing count of the real
// segment from q to that r. Only the ray's direction is approximate — a scaled, non-normalized
// direction, which is all the parity argument needs.
//
// Degenerate rays and the fixed list. A segment can graze the surface, meeting a triangle in one of
// its edges or corners; that triangle is then neither a crossing nor a miss, and counting it either
// way would be wrong. Such a ray is abandoned as soon as one is found and the next direction in
// `kRayDirections` is tried; the first ray that stays non-degenerate decides. The list is fixed, so
// which direction is used never depends on anything but its order in the array (D-004), and its
// directions are skewed rather than axis-aligned, so a ray rarely meets an edge or a corner of an
// axis-aligned or integer-coordinate mesh exactly.
//
// Zero-area triangles are ignored: repeated or collinear vertices have no plane, `orient3d` gives 0
// for every point, and such a triangle would make every ray degenerate and carry no surface anyway.
//
// The undecided case is the last resort: all eight directions degenerate at once. It is not expected
// in practice; it is returned rather than guessed at, so the caller is never handed a wrong
// inside/outside answer.
//
// Precondition: m is closed (every edge shared by two triangles) and every index of every triangle is
// below m.points.size(); otherwise "inside" has no meaning or a point is read out of range. NaN and
// infinite coordinates are outside the contract, as for the predicates this is built from.
//
// Cost: O(triangles) for the "on" test, then O(triangles) per ray tried, one ray for all but a
// degenerate q.
//
// Thread safety: reads m and q only, so concurrent calls on one const TriMesh are safe.
//
// Only <array>, <cmath>, <cstdint>, "cad/math/point2.hpp", "cad/math/point3.hpp",
// "cad/math/predicates.hpp", "cad/math/predicates3d.hpp", "cad/math/vec3.hpp" and
// "cad/mesh/body_mesh.hpp".
#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/predicates.hpp"
#include "cad/math/predicates3d.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::mesh {

// Where a point is relative to a closed mesh.
enum class MeshSide : std::uint8_t {
  outside,
  on,         // on a triangle (its interior, an edge or a corner)
  inside,
  undecided,  // every ray in kRayDirections was degenerate (see point_in_mesh); not expected in
              // practice
};

// The ray directions point_in_mesh tries, in this order (fixed, so the answer is reproducible;
// skewed, so a ray rarely meets an edge or a corner of an axis-aligned or integer-coordinate mesh
// exactly). Each has a component of magnitude exactly 1, which is what makes the far point beyond
// every mesh point.
inline constexpr std::array<cad::math::Vec3, 8> kRayDirections{{
    {1.0, 0.3713, 0.1937},   {-0.2731, 1.0, -0.4143},  {0.5519, -0.3329, 1.0}, {-1.0, -0.6151, 0.2417},
    {0.1709, -1.0, 0.7243},  {-0.4421, 0.2903, -1.0},  {1.0, -0.8237, -0.5101}, {-0.6967, 1.0, 0.9311},
}};

namespace detail {

// p without coordinate `axis` (0: x, 1: y, 2: z): {y, z}, {x, z} or {x, y}. Exact: the coordinates
// are copied, never combined. Any other `axis` gives {x, y}, the same as axis 2.
inline cad::math::Point2 drop(cad::math::Point3 p, int axis) noexcept {
  if (axis == 0) return {p.y, p.z};
  if (axis == 1) return {p.x, p.z};
  return {p.x, p.y};
}

// True when a, b, c are collinear (or equal), which is exactly when the projection onto all three
// coordinate planes is collinear: orient2d of their drop is 0 for axis 2, 1 and 0. A triangle that is
// not flat has a plane, so at least one of those three projections is a proper triangle.
inline bool flat_triangle(cad::math::Point3 a, cad::math::Point3 b, cad::math::Point3 c) noexcept {
  return cad::math::orient2d(drop(a, 2), drop(b, 2), drop(c, 2)) == 0
      && cad::math::orient2d(drop(a, 1), drop(b, 1), drop(c, 1)) == 0
      && cad::math::orient2d(drop(a, 0), drop(b, 0), drop(c, 0)) == 0;
}

// True when q is on the closed triangle a, b, c: its interior, an edge or a corner.
// In: a, b, c, q, finite coordinates, as for point_in_mesh.
// Out: false unless orient3d(a, b, c, q) == 0, i.e. q is in the triangles plane at all. Then the
// first axis in the order 2, 1, 0 whose projection t = orient2d(drop a, drop b, drop c) is nonzero
// projects the question to 2D, and the answer is that q is inside or on that projected triangle: the
// three signs orient2d(drop a, drop b, drop q) * t, orient2d(drop b, drop c, drop q) * t and
// orient2d(drop c, drop a, drop q) * t are all >= 0, zeros being on an edge or a corner.
// A flat triangle has no such axis and gives false for every q, whatever orient3d says.
inline bool on_triangle(cad::math::Point3 a, cad::math::Point3 b, cad::math::Point3 c,
                        cad::math::Point3 q) noexcept {
  if (cad::math::orient3d(a, b, c, q) != 0) return false;
  for (const int axis : {2, 1, 0}) {
    const int t = cad::math::orient2d(drop(a, axis), drop(b, axis), drop(c, axis));
    if (t == 0) continue;
    return cad::math::orient2d(drop(a, axis), drop(b, axis), drop(q, axis)) * t >= 0
        && cad::math::orient2d(drop(b, axis), drop(c, axis), drop(q, axis)) * t >= 0
        && cad::math::orient2d(drop(c, axis), drop(a, axis), drop(q, axis)) * t >= 0;
  }
  return false;
}

}  // namespace detail

// Where q is relative to the closed mesh m.
// In: m, a closed mesh (every edge shared by two triangles) with every index of every triangle below
// m.points.size(); q, a point with finite coordinates. Both are read only.
// Out: MeshSide::on when detail::on_triangle holds for some triangle, in triangle order; otherwise
// the parity of the crossings of the first non-degenerate ray of kRayDirections, odd for inside and
// even for outside; MeshSide::undecided when all eight rays are degenerate. Zero-area triangles are
// ignored. A mesh that is not closed gives an answer all the same: it is the parity of the surface m
// describes, which is not inside/outside of a solid.
// How: 1. the "on" test over all triangles. 2. s = 1.0, then s = fmax(s, 1.0 + fabs(p.axis - q.axis))
// over every coordinate of every point; for each direction d in order, r = q + d * (4.0 * s), and for
// each non-flat triangle in order oq = orient3d(a, b, c, q) and orr = orient3d(a, b, c, r): oq and
// orr equal and nonzero is no crossing, orr == 0 is a degenerate ray, oq == 0 alone is no crossing
// (the segment then meets the plane at q only, which step 1 showed is not on the triangle), and
// otherwise e1 = orient3d(q, r, a, b), e2 = orient3d(q, r, b, c), e3 = orient3d(q, r, c, a) say
// where the line of the segment meets the plane: a crossing when none is 0 and all three have the
// same sign, no crossing when they have both signs (the meeting point is outside the triangle), and a
// degenerate ray when one is 0 without both signs being present (it meets an edge or a corner).
// 3. A degenerate ray is abandoned at once and the next direction tried; if all eight are degenerate
// the answer is undecided.
// Exactness: every decision is an orient3d or orient2d sign, and r is computed once and then used
// unchanged, so the answer depends on the stored coordinates only. Cost: O(triangles) for the "on"
// test plus O(triangles) per ray tried. Thread safety: reads m and q only.
inline MeshSide point_in_mesh(const TriMesh& m, cad::math::Point3 q) noexcept {
  for (const std::array<std::uint32_t, 3>& tri : m.tris) {
    if (detail::on_triangle(m.points[tri[0]], m.points[tri[1]], m.points[tri[2]], q)) {
      return MeshSide::on;
    }
  }

  double s = 1.0;
  for (const cad::math::Point3& p : m.points) {
    s = std::fmax(s, 1.0 + std::fabs(p.x - q.x));
    s = std::fmax(s, 1.0 + std::fabs(p.y - q.y));
    s = std::fmax(s, 1.0 + std::fabs(p.z - q.z));
  }
  const double reach = 4.0 * s;

  for (const cad::math::Vec3& d : kRayDirections) {
    const cad::math::Point3 r = q + d * reach;
    int crossings = 0;
    bool degenerate = false;
    for (const std::array<std::uint32_t, 3>& tri : m.tris) {
      const cad::math::Point3 a = m.points[tri[0]];
      const cad::math::Point3 b = m.points[tri[1]];
      const cad::math::Point3 c = m.points[tri[2]];
      if (detail::flat_triangle(a, b, c)) continue;
      const int oq = cad::math::orient3d(a, b, c, q);
      const int orr = cad::math::orient3d(a, b, c, r);
      if (oq == orr && oq != 0) continue;  // q and r on one side of the plane
      if (orr == 0) {                      // r lies in the plane: the ray cannot be counted
        degenerate = true;
        break;
      }
      if (oq == 0) continue;  // the segment meets the plane at q only, and q is not on the triangle
      const int e1 = cad::math::orient3d(q, r, a, b);
      const int e2 = cad::math::orient3d(q, r, b, c);
      const int e3 = cad::math::orient3d(q, r, c, a);
      if (e1 == 0 || e2 == 0 || e3 == 0) {
        const bool any_above = (e1 > 0) || (e2 > 0) || (e3 > 0);
        const bool any_below = (e1 < 0) || (e2 < 0) || (e3 < 0);
        if (any_above && any_below) continue;  // the meeting point is beyond an edge, not on it
        degenerate = true;                     // the ray meets an edge or a corner
        break;
      }
      if (e1 == e2 && e2 == e3) ++crossings;  // the segment crosses the triangle's interior
    }
    if (degenerate) continue;
    return (crossings % 2) != 0 ? MeshSide::inside : MeshSide::outside;
  }
  return MeshSide::undecided;
}

}  // namespace cad::mesh
