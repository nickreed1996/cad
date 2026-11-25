// profile_stair_test.cpp — acceptance tests for T-283: stair_steps (cad/model/profile_stair.hpp)
// reads a revolve profile — a polygon in (r, z) — as a stair: the steps of a stepped shaft (D-021).
//
// - a stair listed from either end gives the same steps, first step at the lower z; z0 is where
//   the shaft starts; the numbers are copied, not recomputed;
// - what a stair is: on the axis at both ends, radial and axial edges in turn, z never back;
// - errors with the file's point they name: too few points, a point that is not finite, an end off
//   the axis, no length, a taper, two edges of one kind in a row, z going back, a step on or
//   below the axis; the order of the checks; a failure carries no steps;
// - the tolerance decides what counts as radial, axial and on the axis.
#include "cad/model/profile_stair.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/ops/shaft_solid.hpp"

namespace m = cad::model;
using E = m::StairError;
using Points = std::vector<std::array<double, 2>>;
using Steps = std::vector<cad::ops::ShaftStep>;

namespace {

constexpr double kTol = 1e-6;

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

bool is(const m::StairResult& r, double z0, const Steps& want) {
  if (r.error != E::none || r.point != 0u || !near(r.z0, z0) || r.steps.size() != want.size()) return false;
  for (std::size_t i = 0; i < want.size(); ++i)
    if (!near(r.steps[i].radius, want[i].radius) || !near(r.steps[i].length, want[i].length)) return false;
  return true;
}

bool fails(const Points& p, E e, std::uint32_t point, double tol = kTol) {
  const m::StairResult r = m::stair_steps(p, tol);
  return r.error == e && r.point == point && r.steps.empty() && near(r.z0, 0.0);
}

Points reversed(const Points& p) { return Points(p.rbegin(), p.rend()); }

// Radius 10 from z = 0 to 20, then radius 6 to z = 50.
const Points kShaft = {{0, 0}, {10, 0}, {10, 20}, {6, 20}, {6, 50}, {0, 50}};

}  // namespace

CAD_TEST(stairs) {
  CAD_CHECK(is(m::stair_steps(kShaft, kTol), 0.0, {{10, 20}, {6, 30}}));
  // Listed from the other end: the same shaft, the first step still the one at the lower z.
  CAD_CHECK(is(m::stair_steps(reversed(kShaft), kTol), 0.0, {{10, 20}, {6, 30}}));
  // One step: a plain cylinder. It starts where the profile does.
  CAD_CHECK(is(m::stair_steps(Points{{0, 5}, {8, 5}, {8, 17}, {0, 17}}, kTol), 5.0, {{8, 12}}));
  CAD_CHECK(is(m::stair_steps(Points{{0, 17}, {8, 17}, {8, 5}, {0, 5}}, kTol), 5.0, {{8, 12}}));
  // Up, a groove, and negative z.
  CAD_CHECK(is(m::stair_steps(Points{{0, -10}, {4, -10}, {4, 0}, {9, 0}, {9, 3}, {2, 3}, {2, 8}, {7, 8}, {7, 30}, {0, 30}}, kTol),
               -10.0, {{4, 10}, {9, 3}, {2, 5}, {7, 22}}));
  // The radius of a step is its first point's; its length is the difference of its two z values.
  CAD_CHECK(is(m::stair_steps(Points{{0, 0}, {10, 0}, {10.0000004, 20}, {6, 20}, {6, 50}, {0, 50}}, kTol), 0.0,
               {{10, 20}, {6, 30}}));
}

CAD_TEST(not_a_stair) {
  // Fewer than four points cannot be one step.
  CAD_CHECK(fails(Points{}, E::too_few, 0) && fails(Points{{0, 0}, {5, 0}, {0, 9}}, E::too_few, 0));
  // A point that is not finite: the first such point.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, nan}, {inf, 20}, {6, 50}, {0, 50}}, E::bad_point, 2));
  CAD_CHECK(fails(Points{{nan, 0}, {10, 0}, {10, 20}, {0, 20}}, E::bad_point, 0));
  CAD_CHECK(fails(Points{{0, 0}, {inf, 0}, {10, 20}, {0, 20}}, E::bad_point, 1));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, -inf}, {0, 20}}, E::bad_point, 2));
  // Both ends on the axis: the first point is judged before the last.
  CAD_CHECK(fails(Points{{1, 0}, {10, 0}, {10, 20}, {0, 20}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {3, 20}}, E::off_axis, 3));
  CAD_CHECK(fails(Points{{2, 0}, {10, 0}, {10, 20}, {3, 20}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{-1, 0}, {10, 0}, {10, 20}, {0, 20}}, E::off_axis, 0));
  // The two ends at the same z: no length to revolve along.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {5, 20}, {5, 0.0000005}, {0, 0.0000005}}, E::no_length, 0));
  // A slanted edge is a cone: named by the point it starts at, in the file's order.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {8, 20}, {0, 20}}, E::taper, 1));
  CAD_CHECK(fails(Points{{0, 0}, {10, 5}, {10, 20}, {0, 20}}, E::taper, 0));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {6, 22}, {6, 50}, {0, 50}}, E::taper, 2));
  // ... also when the list runs from the top: the edge between file points 3 and 2 starts, in the
  // shaft's direction, at file point 3.
  CAD_CHECK(fails(reversed(Points{{0, 0}, {10, 0}, {10, 20}, {6, 22}, {6, 50}, {0, 50}}), E::taper, 3));
  // Two edges of one kind in a row (a point in the middle of a straight side), or a repeated point.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 8}, {10, 20}, {0, 20}}, E::not_stair, 2));
  CAD_CHECK(fails(Points{{0, 0}, {4, 0}, {10, 0}, {10, 20}, {0, 20}}, E::not_stair, 1));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 0}, {10, 20}, {0, 20}}, E::not_stair, 1));
  CAD_CHECK(fails(Points{{0, 0}, {0, 20}, {10, 20}, {10, 40}, {0, 40}}, E::not_stair, 0));
  // z going back: an undercut.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {6, 20}, {6, 12}, {3, 12}, {3, 50}, {0, 50}}, E::backwards, 3));
  // A step on the axis or beyond it.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {-4, 20}, {-4, 30}, {0, 30}}, E::bad_radius, 3));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0, 20}, {0, 30}}, E::bad_radius, 3));
  // ... or within tol of it: thinner than the tolerance is no step.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0.0000005, 20}, {0.0000005, 30}, {0, 30}}, E::bad_radius, 3));
  // An axial edge that both goes back and lies beyond the axis is reported as going back.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {-4, 20}, {-4, 12}, {3, 12}, {3, 50}, {0, 50}}, E::backwards, 3));
  // A failure carries nothing, and the tolerance is judged first.
  CAD_CHECK(fails(kShaft, E::bad_tolerance, 0, 0.0) && fails(kShaft, E::bad_tolerance, 0, -1.0) &&
            fails(kShaft, E::bad_tolerance, 0, nan) && fails(kShaft, E::bad_tolerance, 0, inf));
  CAD_CHECK(fails(Points{}, E::bad_tolerance, 0, 0.0));
}

CAD_TEST(the_tolerance) {
  // Within tol counts as on the axis, as radial and as axial; beyond it does not.
  CAD_CHECK(is(m::stair_steps(Points{{0.0000005, 0}, {10, 0.0000005}, {10, 20}, {-0.0000005, 20}}, kTol), 0.0, {{10, 19.9999995}}));
  CAD_CHECK(fails(Points{{0.000002, 0}, {10, 0}, {10, 20}, {0, 20}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0.000002}, {10, 20}, {0, 20}}, E::taper, 0));
  // With a coarser tolerance the same list is a stair.
  CAD_CHECK(m::stair_steps(Points{{0, 0}, {10, 0.000002}, {10, 20}, {0, 20}}, 1e-5).error == E::none);
  // A step thinner than tol is no step: its radial edge does not move.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {10.0000005, 20}, {10.0000005, 50}, {0, 50}}, E::not_stair, 2));
  // The values of the enum are fixed (the report prints them from a table).
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_tolerance) == 1 && static_cast<int>(E::too_few) == 2 &&
            static_cast<int>(E::bad_point) == 3 && static_cast<int>(E::off_axis) == 4 && static_cast<int>(E::no_length) == 5 &&
            static_cast<int>(E::taper) == 6 && static_cast<int>(E::not_stair) == 7 && static_cast<int>(E::backwards) == 8 &&
            static_cast<int>(E::bad_radius) == 9);
}
