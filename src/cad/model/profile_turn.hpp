// Reads an `op revolve` profile — a list of (r, z) points, mm — as the sections of a turned solid
// (D-023), the cylinders and cones that cad/ops/turned_solid.hpp builds. Where stair_steps
// (profile_stair.hpp) accepts only steps and refuses a slanted edge, every edge here is read by
// its direction, not by its place in the list.
//
//   (0, -1), (9, -1), (10, 0), (10, 20), (9, 21), (0, 21)
//   // radius 10 with a 1 mm chamfer at each end: z0 = -1 and three sections —
//   // {9, 10, 1} (a cone), {10, 10, 20} (a cylinder), {10, 9, 1} (a cone)
//
// The list is walked from the end where z is lower, so z rises across the solid. q(k) is point k
// of that walking order; the edges are:
//
//   edge of q(k) -> q(k+1)   kind     becomes
//   z does not change        radial   a flat face: the start, the end or a shoulder — no section
//   z changes, r does not    axial    a cylinder
//   z and r both change      slanted  a cone
//
// A wall's section copies its two radii from the points it starts and ends at, and its length from
// the difference of their z values. A shoulder is not in the result either: make_turned_solid
// finds it where one section ends at another radius than the next section starts with.
//
// Refused, with the point the writer can find in the file:
//   no_corner   a point on the line through its two neighbours. Every point of a profile must be a
//               corner, so that one face is written one way: a point written twice, two radial
//               edges in a row, two axial edges in a row and one cone written as two all fail it.
//   backwards   an edge that goes back along the axis. An undercut cannot be turned from the side
//               and is not built.
//   bad_radius  a wall that touches or crosses the axis. Such a wall ends in a point or an apex,
//               which needs a vertex on the axis; that is not built yet.
//
// Either listing direction is accepted: a profile is a closed outline and where its list starts is
// the writer's choice, as for a polygon pocket. An error names the point by its index in the list
// as given.
//
// Cost: O(n). Thread safety: pure; reads pts only.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/ops/turned_solid.hpp"

namespace cad::model {

// Why turn_sections refused the list; the values are fixed (0, 1, 2, ...).
enum class TurnError : std::uint8_t {
  none,
  bad_tolerance,  // tol is not finite and > 0
  too_few,        // fewer than 4 points
  bad_point,      // a coordinate is not finite                        (point = that point)
  off_axis,       // the first or the last point is not on the axis    (point = that point)
  no_length,      // the first and the last point are at the same z
  no_corner,      // a point on the line through its two neighbours    (point = that point)
  backwards,      // an edge that goes back along the axis             (point = where it starts)
  bad_radius,     // a wall that touches or crosses the axis           (point = the point on it)
};

// On success error == none, point == 0, z0 is the z the solid starts at and sections are its
// sections from there. On failure sections is empty, z0 is 0 and point is the index, IN THE LIST
// AS GIVEN, of the point the error names (0 where it names none).
struct TurnProfile {
  TurnError error = TurnError::none;
  std::uint32_t point = 0;
  double z0 = 0.0;
  std::vector<cad::ops::TurnSection> sections;
};

// The sections of the turned solid `pts`: pairs (r, z) in mm, the closed outline of a revolved
// profile whose first and last point are on the axis (r within tol). `tol` is in mm and must be
// finite and > 0; "within tol" below means std::fabs of the difference is <= tol.
//
// The list may be written from either end; it is read from the end where z is lower, so the
// sections come with the lower end first and z0 is that end's z. One section per edge that rises
// along the axis: its radii are that edge's two r values, its length the difference of the two z
// values as given. A radial edge gives no section.
//
// Checks run in this order and the first failure ends the call, with that error, the point that
// caused it and no sections: bad_tolerance on tol; too_few when there are fewer than 4 points;
// bad_point on a non-finite coordinate; off_axis on the first, then the last, point; no_length
// when the two ends are within tol in z; then no_corner for i = 1 .. n-2 in the list as given —
// point i is within tol of the line through its two neighbours; then the edges in walking order:
// backwards on an edge that goes back along the axis, bad_radius on a wall whose start or end is
// within tol of the axis.
inline TurnProfile turn_sections(std::span<const std::array<double, 2>> pts, double tol) {
  const std::size_t n = pts.size();
  const auto fail = [](TurnError e, std::size_t k) {
    return TurnProfile{e, static_cast<std::uint32_t>(k), 0.0, {}};
  };
  if (!(std::isfinite(tol) && tol > 0.0)) {
    return fail(TurnError::bad_tolerance, 0);
  }
  if (n < 4) {
    return fail(TurnError::too_few, 0);
  }
  for (std::size_t i = 0; i != n; ++i) {
    if (!std::isfinite(pts[i][0]) || !std::isfinite(pts[i][1])) {
      return fail(TurnError::bad_point, i);
    }
  }
  if (!(std::fabs(pts[0][0]) <= tol)) {
    return fail(TurnError::off_axis, 0);
  }
  if (!(std::fabs(pts[n - 1][0]) <= tol)) {
    return fail(TurnError::off_axis, n - 1);
  }
  const double span = pts[n - 1][1] - pts[0][1];
  if (!(std::fabs(span) > tol)) {
    return fail(TurnError::no_length, 0);
  }

  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double ar = pts[i + 1][0] - pts[i - 1][0];
    const double az = pts[i + 1][1] - pts[i - 1][1];
    const double br = pts[i][0] - pts[i - 1][0];
    const double bz = pts[i][1] - pts[i - 1][1];
    const double cross = ar * bz - az * br;
    const double len = std::sqrt(ar * ar + az * az);
    if (std::fabs(cross) <= tol * len) {
      return fail(TurnError::no_corner, i);
    }
  }

  const bool forwards = span > 0.0;
  const auto q = [&](std::size_t k) -> const std::array<double, 2>& {
    return forwards ? pts[k] : pts[n - 1 - k];
  };
  const auto as_given = [&](std::size_t k) { return forwards ? k : n - 1 - k; };

  TurnProfile out;
  for (std::size_t k = 0; k + 1 < n; ++k) {
    const std::array<double, 2>& from = q(k);
    const std::array<double, 2>& to = q(k + 1);
    const double dz = to[1] - from[1];
    if (!(std::fabs(dz) > tol)) {
      continue;
    }
    if (dz < 0.0) {
      return fail(TurnError::backwards, as_given(k));
    }
    if (!(from[0] > tol)) {
      return fail(TurnError::bad_radius, as_given(k));
    }
    if (!(to[0] > tol)) {
      return fail(TurnError::bad_radius, as_given(k + 1));
    }
    out.sections.push_back(cad::ops::TurnSection{from[0], to[0], dz});
  }

  out.z0 = q(0)[1];
  return out;
}

}  // namespace cad::model
