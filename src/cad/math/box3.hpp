// box3.hpp — Box3: an axis-aligned box of points in 3D, the cheap rejection test that runs before
// exact geometry.
//
// What it is for. Topology (M3) gives every vertex, edge, face and body a bounding box. Two bodies
// whose boxes do not overlap cannot intersect, so intersections, booleans and selection reject
// far-apart pairs on six comparisons instead of paying for the exact geometry. A box is six doubles
// and the tests below are comparisons, min and max, which is what makes the rejection cheap.
//
// Closed boxes. A box holds every point p with lo.x <= p.x <= hi.x and the same for y and z, faces
// included. Overlap is therefore inclusive too: two boxes that only touch, a.hi.x == b.lo.x, share
// the points on that face and overlaps() reports true. Same for contains(): a point on a face is in
// the box.
//
// The empty box is a value, not a special case. It is Box3{}, whose bounds are lo = +infinity and
// hi = -infinity on every axis, so lo > hi and is_empty() holds. Because infinity compares greater
// than every finite value and less than nothing, the min and max in expanded() and merged() do the
// right thing with no branch: expanding the empty box by a point gives that point's box, and merging
// it with any box gives that box. It contains and overlaps nothing. A box can also be empty on one
// axis only, e.g. lo.z > hi.z; is_empty() reports that too.
//
// NaN. No operation produces NaN from finite inputs. A NaN bound makes is_empty() true, because the
// test is written as !(lo.x <= hi.x && lo.y <= hi.y && lo.z <= hi.z) and every comparison with NaN is
// false; a box with a NaN bound overlaps nothing and contains no point. A NaN coordinate of a point
// passed to expanded() leaves that axis unchanged, since the comparisons that would move a bound are
// false against NaN. contains() is false for a NaN coordinate.
//
// Exactness. Every operation here is comparisons, min and max, or one subtraction and one addition
// per bound, with the formulas fixed exactly as written, so the same inputs give bit-identical
// results in every build and at any thread count (docs/decisions/D-004). The one rounding is in
// padded(): lo - d and hi + d are rounded to nearest, so the padded box may miss points within an ulp
// of its faces; callers padding by a tolerance pad by more than that.
//
// Only <limits> (infinity) and the project headers "cad/math/point3.hpp" and "cad/math/vec3.hpp".
#pragma once

#include <limits>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::math {

namespace detail {
// The two infinities a Box3 starts with: lo on the +inf side, hi on the -inf side, so a fresh box is
// empty and expanding it by the first point gives that point's box.
inline constexpr double kBoxPosInf = std::numeric_limits<double>::infinity();
inline constexpr double kBoxNegInf = -std::numeric_limits<double>::infinity();
}  // namespace detail

// An axis-aligned box: every point p with lo.x <= p.x <= hi.x and the same for y and z (closed).
// Holds nothing but the two corners, so an array of them is flat and trivially copyable. The default
// is the empty box; see the file header for the other corner cases.
struct Box3 {
  Point3 lo{detail::kBoxPosInf, detail::kBoxPosInf, detail::kBoxPosInf};
  Point3 hi{detail::kBoxNegInf, detail::kBoxNegInf, detail::kBoxNegInf};
};

// The empty box: Box3{}, lo = +infinity and hi = -infinity on every axis. Contains and overlaps
// nothing; inside every box.
constexpr Box3 empty_box() noexcept { return {}; }

// True when b holds no point: lo > hi on any axis. Written with ! so a NaN bound counts as empty,
// and true for the default box and for a box empty on one axis only.
constexpr bool is_empty(const Box3& b) noexcept {
  return !(b.lo.x <= b.hi.x && b.lo.y <= b.hi.y && b.lo.z <= b.hi.z);
}

// The smallest box holding the single point p: {p, p}. Never empty.
constexpr Box3 point_box(Point3 p) noexcept { return {p, p}; }

// The smallest box holding b and p: on each axis lo takes the smaller and hi the larger of the two.
// A NaN coordinate of p compares false against both bounds and so changes nothing on its axis. The
// empty box grows to point_box(p).
constexpr Box3 expanded(const Box3& b, Point3 p) noexcept {
  return {Point3{p.x < b.lo.x ? p.x : b.lo.x, p.y < b.lo.y ? p.y : b.lo.y,
                 p.z < b.lo.z ? p.z : b.lo.z},
          Point3{p.x > b.hi.x ? p.x : b.hi.x, p.y > b.hi.y ? p.y : b.hi.y,
                 p.z > b.hi.z ? p.z : b.hi.z}};
}

// The smallest box holding both a and b: on each axis lo takes the smaller and hi the larger of the
// two bounds. Merging with the empty box changes nothing. A NaN bound comes from a, never from b.
constexpr Box3 merged(const Box3& a, const Box3& b) noexcept {
  return {Point3{b.lo.x < a.lo.x ? b.lo.x : a.lo.x, b.lo.y < a.lo.y ? b.lo.y : a.lo.y,
                 b.lo.z < a.lo.z ? b.lo.z : a.lo.z},
          Point3{b.hi.x > a.hi.x ? b.hi.x : a.hi.x, b.hi.y > a.hi.y ? b.hi.y : a.hi.y,
                 b.hi.z > a.hi.z ? b.hi.z : a.hi.z}};
}

// The box grown by d on every side: lo - d and hi + d on each axis. d >= 0 is a distance, a
// tolerance; an empty box is returned unchanged, because a box empty on one axis only has finite
// bounds (say lo.z = 1, hi.z = 0) and padding them would make it non-empty. Not constexpr: it is the
// one operation that rounds.
inline Box3 padded(const Box3& b, double d) noexcept {
  if (is_empty(b)) return b;
  return {Point3{b.lo.x - d, b.lo.y - d, b.lo.z - d}, Point3{b.hi.x + d, b.hi.y + d, b.hi.z + d}};
}

// True when p lies in the closed box b: lo <= p <= hi on every axis, faces included. False for an
// empty box, and false if p or b has a NaN coordinate.
constexpr bool contains(const Box3& b, Point3 p) noexcept {
  return b.lo.x <= p.x && p.x <= b.hi.x && b.lo.y <= p.y && p.y <= b.hi.y && b.lo.z <= p.z &&
         p.z <= b.hi.z;
}

// True when the closed boxes a and b share at least one point: a.lo <= b.hi && b.lo <= a.hi on every
// axis. Boxes that only touch, a.hi.x == b.lo.x, overlap. False when either box is empty or has a NaN
// bound.
constexpr bool overlaps(const Box3& a, const Box3& b) noexcept {
  return a.lo.x <= b.hi.x && b.lo.x <= a.hi.x && a.lo.y <= b.hi.y && b.lo.y <= a.hi.y &&
         a.lo.z <= b.hi.z && b.lo.z <= a.hi.z;
}

// True when every point of inner lies in outer: outer.lo <= inner.lo && inner.hi <= outer.hi on every
// axis, faces included. True for an empty inner, which has no point to fail, so every box contains
// it; false for a non-empty inner and an empty outer.
constexpr bool contains(const Box3& outer, const Box3& inner) noexcept {
  if (is_empty(inner)) return true;
  return outer.lo.x <= inner.lo.x && inner.hi.x <= outer.hi.x && outer.lo.y <= inner.lo.y &&
         inner.hi.y <= outer.hi.y && outer.lo.z <= inner.lo.z && inner.hi.z <= outer.hi.z;
}

// The centre of b, lo + (hi - lo) * 0.5 per axis. That form, not (lo + hi) / 2, so two large finite
// bounds give a finite centre. Meaningless for an empty box.
constexpr Point3 center(const Box3& b) noexcept {
  return {b.lo.x + (b.hi.x - b.lo.x) * 0.5, b.lo.y + (b.hi.y - b.lo.y) * 0.5,
          b.lo.z + (b.hi.z - b.lo.z) * 0.5};
}

// The extent hi - lo per axis: the side lengths of b. Meaningless for an empty box.
constexpr Vec3 size(const Box3& b) noexcept { return {b.hi.x - b.lo.x, b.hi.y - b.lo.y, b.hi.z - b.lo.z}; }

}  // namespace cad::math
