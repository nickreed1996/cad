// profile_turn_test.cpp — acceptance tests for T-291: turn_sections (cad/model/profile_turn.hpp)
// reads a revolve profile — a polygon in (r, z) — as the sections of a turned solid: cylinders and
// cones, with shoulders where the profile moves radially (D-023).
//
// - a stair gives the sections stair_steps gives as steps; a profile listed from either end gives
//   the same sections, the first at the lower z; z0 is where the solid starts;
// - slanted edges are cone sections: a taper between shoulders, a chamfer with no shoulder;
// - the sections build: make_turned_solid takes them;
// - errors with the file's point they name: too few points, a point that is not finite, an end off
//   the axis, no length, a point that is no corner, z going back, a wall on or behind the axis;
//   the order of the checks; a failure carries no sections;
// - the tolerance decides what is radial, what is on the axis and what is a corner.
#include "cad/model/profile_turn.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/model/profile_stair.hpp"
#include "cad/ops/turned_solid.hpp"

namespace m = cad::model;
using E = m::TurnError;
using Points = std::vector<std::array<double, 2>>;
using Sections = std::vector<cad::ops::TurnSection>;

namespace {

constexpr double kTol = 1e-6;

bool same(double a, double b) { return !(a < b) && !(b < a); }
bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

bool is(const m::TurnProfile& r, double z0, const Sections& want) {
  if (r.error != E::none || r.point != 0u || !same(r.z0, z0) || r.sections.size() != want.size()) return false;
  for (std::size_t i = 0; i < want.size(); ++i) {
    // The radii are copied from the points; a length is one subtraction.
    if (!same(r.sections[i].r0, want[i].r0) || !same(r.sections[i].r1, want[i].r1) ||
        !near(r.sections[i].length, want[i].length))
      return false;
  }
  return true;
}

bool fails(const Points& p, E e, std::uint32_t point, double tol = kTol) {
  const m::TurnProfile r = m::turn_sections(p, tol);
  return r.error == e && r.point == point && r.sections.empty() && same(r.z0, 0.0);
}

Points reversed(const Points& p) { return Points(p.rbegin(), p.rend()); }

// Radius 10 from z = 0 to 20, then radius 6 to z = 50.
const Points kShaft = {{0, 0}, {10, 0}, {10, 20}, {6, 20}, {6, 50}, {0, 50}};
// Radius 10 with a 1 mm chamfer at each end, from z = -1 to 21.
const Points kChamfered = {{0, -1}, {9, -1}, {10, 0}, {10, 20}, {9, 21}, {0, 21}};

}  // namespace

CAD_TEST(a_stair_reads_as_stair_steps_reads_it) {
  for (const Points& p : {kShaft, reversed(kShaft), Points{{0, 5}, {8, 5}, {8, 17}, {0, 17}},
                          Points{{0, -30}, {4, -30}, {4, -10}, {12, -10}, {12, -2}, {6, -2}, {6, 3}, {10, 3}, {10, 23}, {0, 23}}}) {
    const m::StairResult s = m::stair_steps(p, kTol);
    const m::TurnProfile r = m::turn_sections(p, kTol);
    CAD_REQUIRE(s.error == m::StairError::none && r.error == E::none && r.point == 0u);
    CAD_REQUIRE(r.sections.size() == s.steps.size());
    CAD_CHECK(same(r.z0, s.z0));
    for (std::size_t i = 0; i < s.steps.size(); ++i)
      CAD_CHECK(same(r.sections[i].r0, s.steps[i].radius) && same(r.sections[i].r1, s.steps[i].radius) &&
                same(r.sections[i].length, s.steps[i].length));
  }
  CAD_CHECK(is(m::turn_sections(kShaft, kTol), 0.0, {{10, 10, 20}, {6, 6, 30}}));
  CAD_CHECK(is(m::turn_sections(reversed(kShaft), kTol), 0.0, {{10, 10, 20}, {6, 6, 30}}));
  CAD_CHECK(is(m::turn_sections(Points{{0, 17}, {8, 17}, {8, 5}, {0, 5}}, kTol), 5.0, {{8, 8, 12}}));
}

CAD_TEST(slanted_edges_are_cones) {
  // A chamfer at each end: three sections and no radial edge between them.
  CAD_CHECK(is(m::turn_sections(kChamfered, kTol), -1.0, {{9, 10, 1}, {10, 10, 20}, {10, 9, 1}}));
  // From the other end the walk is the same: a cone's radii are in walking order, not list order.
  CAD_CHECK(is(m::turn_sections(reversed(kChamfered), kTol), -1.0, {{9, 10, 1}, {10, 10, 20}, {10, 9, 1}}));
  // One cone: a plain frustum. Narrowing and widening.
  CAD_CHECK(is(m::turn_sections(Points{{0, 0}, {10, 0}, {4, 8}, {0, 8}}, kTol), 0.0, {{10, 4, 8}}));
  CAD_CHECK(is(m::turn_sections(Points{{0, 8}, {10, 8}, {4, 0}, {0, 0}}, kTol), 0.0, {{4, 10, 8}}));
  // A taper between two shoulders, and a cone straight onto a cone.
  CAD_CHECK(is(m::turn_sections(Points{{0, 0}, {10, 0}, {10, 20}, {6, 20}, {8, 30}, {8, 35}, {12, 35}, {4, 45}, {0, 45}}, kTol), 0.0,
               {{10, 10, 20}, {6, 8, 10}, {8, 8, 5}, {12, 4, 10}}));
  CAD_CHECK(is(m::turn_sections(Points{{0, 2}, {3, 2}, {5, 4}, {6, 10}, {0, 10}}, kTol), 2.0, {{3, 5, 2}, {5, 6, 6}}));
  // A radial edge is no section, whichever way it goes and wherever it is.
  CAD_CHECK(is(m::turn_sections(Points{{0, 0}, {5, 0}, {5, 3}, {9, 3}, {9, 4}, {2, 4}, {2, 9}, {0, 9}}, kTol), 0.0,
               {{5, 5, 3}, {9, 9, 1}, {2, 2, 5}}));
}

CAD_TEST(the_sections_build) {
  const m::TurnProfile r = m::turn_sections(kChamfered, kTol);
  CAD_REQUIRE(r.error == E::none);
  const cad::ops::TurnedSolidBuild b = cad::ops::make_turned_solid(cad::geom::Plane{}, 0, 0, r.sections, kTol);
  CAD_CHECK(b.error == cad::ops::TurnedSolidError::none && b.body.faces.size() == 5u);
  const m::TurnProfile t = m::turn_sections(Points{{0, 0}, {10, 0}, {10, 20}, {6, 20}, {8, 30}, {8, 35}, {12, 35}, {4, 45}, {0, 45}}, kTol);
  CAD_REQUIRE(t.error == E::none);
  CAD_CHECK(cad::ops::make_turned_solid(cad::geom::Plane{}, 0, 0, t.sections, kTol).body.faces.size() == 8u);
}

CAD_TEST(errors) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double tol : {0.0, -1.0, nan, inf}) CAD_CHECK(fails(kShaft, E::bad_tolerance, 0, tol));
  CAD_CHECK(fails(Points{}, E::too_few, 0));
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {0, 9}}, E::too_few, 0));   // a pointed cone: three points
  CAD_CHECK(fails(Points{{0, 0}, {nan, 0}, {10, 20}, {0, 20}}, E::bad_point, 1));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, inf}, {0, 20}}, E::bad_point, 2));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0, -inf}}, E::bad_point, 3));
  CAD_CHECK(fails(Points{{1, 0}, {10, 0}, {10, 20}, {0, 20}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {2, 20}}, E::off_axis, 3));
  CAD_CHECK(fails(Points{{-1, 0}, {10, 0}, {10, 20}, {0, 20}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {-1, 20}}, E::off_axis, 3));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0, 0}}, E::no_length, 0));
  // A point on the line through its neighbours is no corner: the point named is that one.
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {10, 0}, {10, 20}, {0, 20}}, E::no_corner, 1));          // radial, radial
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 8}, {10, 20}, {0, 20}}, E::no_corner, 2));         // axial, axial
  CAD_CHECK(fails(Points{{0, 0}, {4, 0}, {6, 5}, {8, 10}, {0, 10}}, E::no_corner, 2));            // one cone in two
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 0}, {10, 20}, {0, 20}}, E::no_corner, 1));         // a point twice
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {6, 0}, {6, 20}, {0, 20}}, E::no_corner, 1));           // out and back in
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0, 20}, {0, 20}}, E::no_corner, 3));
  CAD_CHECK(fails(reversed(Points{{0, 0}, {5, 0}, {10, 0}, {10, 20}, {0, 20}}), E::no_corner, 3));   // as listed
  // z going back: an undercut. The point named is where that edge starts in the WALK, by its
  // index in the list as given.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {6, 20}, {6, 15}, {3, 15}, {3, 40}, {0, 40}}, E::backwards, 3));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {6, 12}, {6, 40}, {0, 40}}, E::backwards, 2));  // a slanted undercut
  CAD_CHECK(fails(reversed(Points{{0, 0}, {10, 0}, {10, 20}, {6, 20}, {6, 15}, {3, 15}, {3, 40}, {0, 40}}), E::backwards, 4));
  // A wall may not touch the axis: a point, or the apex of a cone. The point named is the one on
  // the axis.
  CAD_CHECK(fails(Points{{0, 0}, {5, 9}, {5, 12}, {0, 12}}, E::bad_radius, 0));                    // starts as a cone tip
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {5, 9}, {0, 12}}, E::bad_radius, 3));                     // ends as one
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {0, 6}, {5, 12}, {0, 12}}, E::bad_radius, 2));            // an hourglass
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {5, 5}, {-2, 5}, {-2, 9}, {0, 9}}, E::bad_radius, 3));    // beyond the axis
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {5, 5}, {-2, 9}, {0, 9}}, E::bad_radius, 3));
  CAD_CHECK(fails(reversed(Points{{0, 0}, {5, 9}, {5, 12}, {0, 12}}), E::bad_radius, 3));
  // Order: tolerance, count, finite, the ends, the length, corners — all before the walk; in the
  // walk the first edge at fault, and on it backwards before bad_radius, the start before the end.
  CAD_CHECK(fails(Points{{nan, 0}}, E::too_few, 0));
  CAD_CHECK(fails(Points{{1, 0}, {nan, 0}, {10, 20}, {0, 20}}, E::bad_point, 1));
  CAD_CHECK(fails(Points{{1, 0}, {10, 0}, {10, 20}, {2, 0}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {10, 0}, {0, 0}}, E::no_length, 0));
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {10, 0}, {10, 20}, {10, 10}, {0, 10}}, E::no_corner, 1));
  CAD_CHECK(fails(Points{{0, 0}, {-3, 4}, {-3, 2}, {5, 2}, {5, 9}, {0, 9}}, E::bad_radius, 0));
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {5, 9}, {-1, 4}, {-1, 12}, {0, 12}}, E::backwards, 2));
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {-1, 4}, {-1, 12}, {0, 12}}, E::bad_radius, 2));
  CAD_CHECK(fails(Points{{0, 0}, {5, 0}, {5, 9}, {-1, 9}, {-1, 4}, {3, 4}, {3, 12}, {0, 12}}, E::backwards, 3));
  CAD_CHECK(fails(Points{{0, 0}, {-5, 3}, {-1, 12}, {0, 12}}, E::bad_radius, 0));
  CAD_CHECK(fails(kShaft, E::bad_tolerance, 0, 0.0));
}

CAD_TEST(the_tolerance) {
  // Within tol in z an edge is radial: no section, and no backwards for a hair's step back.
  CAD_CHECK(is(m::turn_sections(Points{{0, 0}, {10, 0.0000005}, {10, 20}, {6, 19.9999995}, {6, 50}, {0, 50}}, kTol), 0.0,
               {{10, 10, 19.9999995}, {6, 6, 30.0000005}}));
  // Beyond tol it is a wall: here a very flat cone that starts on the axis.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0.00001}, {10, 20}, {0, 20}}, E::bad_radius, 0));
  // Exactly tol is still radial (0.5 is exact in binary).
  CAD_CHECK(is(m::turn_sections(Points{{0, 0}, {10, 0.5}, {10, 20}, {0, 20}}, 0.5), 0.0, {{10, 10, 19.5}}));
  // On the axis within tol; a wall point must be MORE than tol from it.
  CAD_CHECK(is(m::turn_sections(Points{{0.0000005, 0}, {10, 0}, {10, 20}, {-0.0000005, 20}}, kTol), 0.0, {{10, 10, 20}}));
  CAD_CHECK(fails(Points{{0.00001, 0}, {10, 0}, {10, 20}, {0, 20}}, E::off_axis, 0));
  CAD_CHECK(fails(Points{{0, 0}, {8, 0}, {0.5, 6}, {6, 6}, {6, 12}, {0, 12}}, E::bad_radius, 2, 0.5));   // a wall's end
  CAD_CHECK(fails(Points{{0, 0}, {8, 0}, {8, 6}, {0.5, 6}, {6, 12}, {0, 12}}, E::bad_radius, 3, 0.5));   // a wall's start
  CAD_CHECK(m::turn_sections(Points{{0, 0}, {8, 0}, {0.75, 6}, {6, 6}, {6, 12}, {0, 12}}, 0.5).error == E::none);
  CAD_CHECK(m::turn_sections(Points{{0.5, 0}, {10, 0}, {10, 20}, {-0.5, 20}}, 0.5).error == E::none);   // exactly tol: on the axis
  CAD_CHECK(m::turn_sections(Points{{0, 0}, {8, 0}, {8, 6}, {0.75, 6}, {6, 12}, {0, 12}}, 0.5).error == E::none);
  // The length: the two ends more than tol apart in z.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0, 0.0000005}}, E::no_length, 0));
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10, 20}, {0, 0.5}}, E::no_length, 0, 0.5));   // exactly tol
  // A corner: the point must be more than tol from the line through its neighbours.
  CAD_CHECK(fails(Points{{0, 0}, {10, 0}, {10.000001, 10}, {10, 20}, {0, 20}}, E::no_corner, 2));
  CAD_CHECK(m::turn_sections(Points{{0, 0}, {10, 0}, {10.00001, 10}, {10, 20}, {0, 20}}, kTol).error == E::none);
  // Exactly tol from the line is no corner: neighbours (4, 0) and (4, 8), the point 0.5 off.
  CAD_CHECK(fails(Points{{0, 0}, {4, 0}, {4.5, 4}, {4, 8}, {0, 8}}, E::no_corner, 2, 0.5));
  CAD_CHECK(m::turn_sections(Points{{0, 0}, {4, 0}, {4.75, 4}, {4, 8}, {0, 8}}, 0.5).error == E::none);
}
