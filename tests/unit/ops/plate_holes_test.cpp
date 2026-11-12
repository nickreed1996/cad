// plate_holes_test.cpp — acceptance tests for T-101: check_plate_holes in cad/ops/plate.hpp.
//
// - valid holes: none, one, several, points exactly tol off the base plane, a base far from the origin,
//   a base in the plane y = 3;
// - each per-hole error, with the hole's index, including the tolerance boundaries (an edge of exactly
//   tol, a point just more than tol off the plane), the first and the closing edge, the first point;
// - the order of the per-hole checks (each check before the next for one hole), of the holes (hole 0
//   fully before hole 1), and of per-hole checks before the layout;
// - the layout errors of check_holes, mapped with their indices.
#include "cad/ops/plate.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/ops/prism.hpp"

namespace ops = cad::ops;
using cad::math::Point3;
using E = ops::PlateHolesError;
using Poly = std::vector<Point3>;

namespace {

constexpr double kTol = 0.5;

// Square [x0, x1] x [y0, y1] in the plane z, anticlockwise about +z.
Poly sq(double x0, double y0, double x1, double y1, double z = 0.0) {
  return {{x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}};
}

Poly reversed(Poly p) {
  std::reverse(p.begin(), p.end());
  return p;
}

const Poly kBase = sq(0, 0, 10, 10);
const Poly kFar{{1000, 2000, -50}, {1010, 2000, -50}, {1010, 2010, -50}, {1000, 2010, -50}};
// In the plane y = 3, anticlockwise about +y (its fan normal is (0, 200, 0)).
const Poly kSide{{0, 3, 0}, {0, 3, 10}, {10, 3, 10}, {10, 3, 0}};
// A square hole [a, b]^2 (in x and z) in the plane y, anticlockwise about +y like kSide.
Poly side_hole(double a, double b, double y = 3.0) { return {{a, y, a}, {a, y, b}, {b, y, b}, {b, y, a}}; }

bool is(const ops::PlateHolesCheck& c, E e, std::size_t hole, std::size_t other) {
  return c.error == e && c.hole == hole && c.other == other;
}

ops::PlateHolesCheck check(const std::vector<Poly>& holes) { return ops::check_plate_holes(kBase, holes, kTol); }

}  // namespace

CAD_TEST(bases_are_valid_prism_bases) {
  // The precondition: every base used here makes a prism.
  CAD_REQUIRE(ops::make_prism(kBase, {0, 0, 2}, kTol).error == ops::PrismError::none);
  CAD_REQUIRE(ops::make_prism(kFar, {0, 0, 2}, kTol).error == ops::PrismError::none);
  CAD_REQUIRE(ops::make_prism(kSide, {0, 2, 0}, kTol).error == ops::PrismError::none);
}

CAD_TEST(valid_holes) {
  CAD_CHECK(is(check({}), E::none, 0, 0));
  CAD_CHECK(is(check({sq(2, 2, 4, 4)}), E::none, 0, 0));
  CAD_CHECK(is(check({sq(1, 1, 3, 3), sq(6, 1, 9, 4), sq(1, 6, 9, 9)}), E::none, 0, 0));
  CAD_CHECK(is(check({Poly{{2, 2, 0}, {8, 2, 0}, {5, 7, 0}}}), E::none, 0, 0));
  // Points exactly tol above and below the plane: accepted (inclusive), the first point included.
  CAD_CHECK(is(check({Poly{{2, 2, -kTol}, {4, 2, kTol}, {4, 4, kTol}, {2, 4, 0}}}), E::none, 0, 0));
  // The plane is through base[0], wherever that is.
  CAD_CHECK(is(ops::check_plate_holes(kFar, {sq(1002, 2002, 1004, 2004, -50)}, kTol), E::none, 0, 0));
  CAD_CHECK(is(ops::check_plate_holes(kSide, {side_hole(2, 4), side_hole(6, 8, 3.25)}, kTol), E::none, 0, 0));
}

CAD_TEST(too_few_points) {
  CAD_CHECK(is(check({Poly{}}), E::too_few_points, 0, 0));
  CAD_CHECK(is(check({sq(1, 1, 2, 2), Poly{{5, 5, 0}, {6, 5, 0}}}), E::too_few_points, 1, 0));
}

CAD_TEST(not_finite) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    for (double bad : {nan, inf, -inf}) {
      for (std::size_t k = 0; k < 4; ++k) {
        Poly h = sq(2, 2, 4, 4);
        (axis == 0 ? h[k].x : axis == 1 ? h[k].y : h[k].z) = bad;
        CAD_CHECK(is(check({sq(6, 6, 8, 8), h}), E::not_finite, 1, 0));
      }
    }
  }
  // Before degenerate: the hole also has a zero-length edge.
  CAD_CHECK(is(check({Poly{{2, 2, 0}, {2, 2, 0}, {4, 4, nan}}}), E::not_finite, 0, 0));
}

CAD_TEST(degenerate) {
  // An edge of exactly tol (strict: refused), the first edge and the closing edge.
  CAD_CHECK(is(check({Poly{{2, 2, 0}, {2.5, 2, 0}, {2.5, 4, 0}, {2, 4, 0}}}), E::degenerate, 0, 0));
  CAD_CHECK(is(check({Poly{{2, 2, 0}, {4, 2, 0}, {4, 4, 0}, {2, 2.5, 0}}}), E::degenerate, 0, 0));
  // Just longer than tol: fine.
  const double just = std::nextafter(2.5, 3.0);
  CAD_CHECK(is(check({Poly{{2, 2, 0}, {just, 2, 0}, {just, 4, 0}, {2, 4, 0}}}), E::none, 0, 0));
  // No area: three points in a row, and a sliver whose doubled area is tol * tol exactly.
  CAD_CHECK(is(check({sq(6, 6, 8, 8), Poly{{1, 1, 0}, {2, 1, 0}, {3, 1, 0}}}), E::degenerate, 1, 0));
  CAD_CHECK(is(check({Poly{{2, 2, 0}, {4, 2, 0}, {3, 2.125, 0}}}), E::degenerate, 0, 0));
  // Before not_planar: points in a row, off the plane.
  CAD_CHECK(is(check({Poly{{1, 1, 3}, {2, 1, 3}, {3, 1, 3}}}), E::degenerate, 0, 0));
}

CAD_TEST(not_planar) {
  const double over = std::nextafter(kTol, 1.0);
  for (std::size_t k = 0; k < 4; ++k) {
    for (double z : {over, -over, 3.0}) {
      Poly h = sq(2, 2, 4, 4);
      h[k].z = z;
      CAD_CHECK(is(check({sq(6, 6, 8, 8), h}), E::not_planar, 1, 0));
    }
  }
  // A hole in a parallel plane, and one standing up across the base plane.
  CAD_CHECK(is(check({sq(2, 2, 4, 4, 1.0)}), E::not_planar, 0, 0));
  CAD_CHECK(is(check({Poly{{2, 2, -1}, {4, 2, -1}, {4, 2, 1}, {2, 2, 1}}}), E::not_planar, 0, 0));
  // Measured from base[0] of the side base, along its normal +y.
  CAD_CHECK(is(ops::check_plate_holes(kSide, {side_hole(2, 4, 3.75)}, kTol), E::not_planar, 0, 0));
  CAD_CHECK(is(ops::check_plate_holes(kFar, {sq(1002, 2002, 1004, 2004, 0)}, kTol), E::not_planar, 0, 0));
  // Before self_intersecting: a crossing hole off the plane.
  CAD_CHECK(is(check({Poly{{1, 1, 2}, {5, 5, 2}, {5, 1, 2}, {1, 2, 2}}}), E::not_planar, 0, 0));
}

CAD_TEST(self_intersecting) {
  // A bow tie whose fan normal points down (its area does not cancel): crossing is reported, not
  // clockwise.
  const Poly bow{{1, 1, 0}, {5, 5, 0}, {5, 1, 0}, {1, 2, 0}};
  CAD_CHECK(is(check({bow}), E::self_intersecting, 0, 0));
  CAD_CHECK(is(check({sq(6, 6, 8, 8), reversed(bow)}), E::self_intersecting, 1, 0));
  // A repeated vertex (touch) in the side base's plane.
  const Poly touch{{2, 3, 2}, {2, 3, 6}, {4, 3, 4}, {6, 3, 6}, {6, 3, 2}, {4, 3, 4}};
  CAD_CHECK(is(ops::check_plate_holes(kSide, {touch}, kTol), E::self_intersecting, 0, 0));
}

CAD_TEST(clockwise) {
  CAD_CHECK(is(check({reversed(sq(2, 2, 4, 4))}), E::clockwise, 0, 0));
  CAD_CHECK(is(check({sq(6, 6, 8, 8), reversed(sq(2, 2, 4, 4))}), E::clockwise, 1, 0));
  CAD_CHECK(is(ops::check_plate_holes(kSide, {reversed(side_hole(2, 4))}, kTol), E::clockwise, 0, 0));
  // A hole that is anticlockwise about +z is clockwise about +y.
  CAD_CHECK(is(ops::check_plate_holes(kSide, {Poly{{2, 3, 2}, {4, 3, 2}, {4, 3, 4}, {2, 3, 4}}}, kTol), E::clockwise,
               0, 0));
}

CAD_TEST(layout) {
  CAD_CHECK(is(check({sq(8, 4, 12, 6)}), E::meets_outer, 0, 0));
  CAD_CHECK(is(check({sq(1, 1, 2, 2), sq(0, 4, 2, 6)}), E::meets_outer, 1, 0));
  CAD_CHECK(is(check({sq(1, 1, 2, 2), sq(3, 3, 4, 4), sq(20, 20, 22, 22)}), E::outside, 2, 0));
  CAD_CHECK(is(check({sq(-5, -5, 15, 15)}), E::outside, 0, 0));
  CAD_CHECK(is(check({sq(8, 8, 9, 9), sq(2, 2, 5, 5), sq(5, 5, 7, 7)}), E::holes_meet, 1, 2));
  CAD_CHECK(is(check({sq(1, 1, 9, 9), sq(3, 3, 5, 5)}), E::hole_in_hole, 1, 0));
  CAD_CHECK(is(check({sq(3, 3, 5, 5), sq(6, 6, 7, 7), sq(1, 1, 9, 9)}), E::hole_in_hole, 0, 2));
  // Layout is decided in the base plane: a hole tol above it is still inside, and the far and side bases
  // project as well as the base at the origin.
  CAD_CHECK(is(check({sq(2, 2, 4, 4, kTol), sq(4, 4, 6, 6, -kTol)}), E::holes_meet, 0, 1));
  CAD_CHECK(is(ops::check_plate_holes(kFar, {sq(1008, 2004, 1012, 2006, -50)}, kTol), E::meets_outer, 0, 0));
  CAD_CHECK(is(ops::check_plate_holes(kSide, {side_hole(1, 9), side_hole(3, 4)}, kTol), E::hole_in_hole, 1, 0));
}

CAD_TEST(order) {
  // Hole 0 is fully checked before hole 1: hole 0 is clockwise, hole 1 has too few points.
  CAD_CHECK(is(check({reversed(sq(2, 2, 4, 4)), Poly{{5, 5, 0}}}), E::clockwise, 0, 0));
  // Every hole's own checks before the layout: holes 0 and 1 are equal (they meet), hole 2 is clockwise.
  CAD_CHECK(is(check({sq(2, 2, 4, 4), sq(2, 2, 4, 4), reversed(sq(6, 6, 8, 8))}), E::clockwise, 2, 0));
  // ... and holes 0 and 1 cross the outer boundary, hole 2 is off the plane.
  CAD_CHECK(is(check({sq(-1, 2, 1, 4), sq(9, 2, 11, 4), sq(6, 6, 8, 8, 1.0)}), E::not_planar, 2, 0));
}
