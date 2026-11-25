// Reads an `op revolve` profile — a list of (r, z) points, mm — as the steps of a stepped shaft
// (D-021). The first revolve builds only a STAIR: an outline of alternating radial and axial
// edges that starts and ends on the axis, so every face of the solid it revolves to is a plane or
// a cylinder.
//
//   (0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50)
//   // radius 10 from z = 0 to 20, then radius 6 from z = 20 to 50: 2 steps, z0 = 0
//
// The list is walked from the end where z is lower, so z rises. q(k) is point k of that walking
// order; an edge's kind is then fixed by its number, and so is what is refused with it:
//
//   edge k (q(k) -> q(k+1))   due      refused
//   even                      radial   no change of r: not_stair
//   odd                       axial    a change of r, or no change of z: not_stair
//                                      z not rising: backwards, an undercut
//                                      r at or within tol of the axis: bad_radius, the profile
//                                        crosses the axis
//   any                       -        r and z both change: taper, a cone, not built yet
//
// Either listing direction is accepted: a profile is a closed outline and where its list starts
// is the writer's choice, as for a polygon pocket. An error names the point by its index in the
// list as given — the point the person can find in the file.
//
// Cost: O(n). Thread safety: pure; reads pts only.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/ops/shaft_solid.hpp"

namespace cad::model {

// Why stair_steps refused the list; the values are fixed (0, 1, 2, ...): a report prints them
// from a table.
enum class StairError : std::uint8_t {
  none,
  bad_tolerance,  // tol is not finite and > 0
  too_few,        // fewer than 4 points
  bad_point,      // a coordinate is not finite                         (point = that point)
  off_axis,       // the first or the last point is not on the axis     (point = that point)
  no_length,      // the first and the last point are at the same z
  taper,          // an edge that changes both r and z (a cone)         (point = where it starts)
  not_stair,      // an edge of the wrong kind for its place            (point = where it starts)
  backwards,      // an axial edge that goes back along the axis        (point = where it starts)
  bad_radius,     // a step on the axis or beyond it                    (point = where its edge starts)
};

// On success error == none, point == 0, z0 is the z the shaft starts at and steps are its steps
// from there, in mm. On failure steps is empty, z0 is 0 and point is the index, IN THE LIST AS
// GIVEN, of the point the error names (0 where it names none).
struct StairResult {
  StairError error = StairError::none;
  std::uint32_t point = 0;
  double z0 = 0.0;
  std::vector<cad::ops::ShaftStep> steps;
};

// The steps of the stair `pts`: pairs (r, z) in mm, the outline of a revolved profile, alternating
// radial and axial edges, the first and the last point on the axis (r within tol). `tol` is in mm
// and must be finite and > 0; "within tol" below means std::fabs of the difference is <= tol.
//
// The list may be written from either end; it is read from the end where z is lower, so the steps
// come with the lower end first, and z0 is that end's z. A step is one axial edge: its radius is
// that edge's r, its length the difference of the two z values as given.
//
// Checks run in this order and the first failure ends the call, with that error, the point that
// caused it and no steps: bad_tolerance on tol; too_few when there are fewer than 4 points;
// bad_point on a non-finite coordinate; off_axis on the first, then the last, point; no_length
// when the two ends are within tol in z; then the edges in walking order as in the table at the
// top of this file. An odd number of points always fails one of those.
inline StairResult stair_steps(std::span<const std::array<double, 2>> pts, double tol) {
  const std::size_t n = pts.size();
  const auto fail = [](StairError e, std::size_t k) {
    return StairResult{e, static_cast<std::uint32_t>(k), 0.0, {}};
  };
  if (!(std::isfinite(tol) && tol > 0.0)) {
    return fail(StairError::bad_tolerance, 0);
  }
  if (n < 4) {
    return fail(StairError::too_few, 0);
  }
  for (std::size_t i = 0; i != n; ++i) {
    if (!std::isfinite(pts[i][0]) || !std::isfinite(pts[i][1])) {
      return fail(StairError::bad_point, i);
    }
  }
  if (!(std::fabs(pts[0][0]) <= tol)) {
    return fail(StairError::off_axis, 0);
  }
  if (!(std::fabs(pts[n - 1][0]) <= tol)) {
    return fail(StairError::off_axis, n - 1);
  }
  const double span = pts[n - 1][1] - pts[0][1];
  if (!(std::fabs(span) > tol)) {
    return fail(StairError::no_length, 0);
  }

  // Walking order: forwards when the list already rises along the axis, backwards otherwise.
  const bool forwards = span > 0.0;
  const auto q = [&](std::size_t k) -> const std::array<double, 2>& {
    return forwards ? pts[k] : pts[n - 1 - k];
  };
  const auto as_given = [&](std::size_t k) { return forwards ? k : n - 1 - k; };

  for (std::size_t k = 0; k + 1 < n; ++k) {
    const std::array<double, 2>& from = q(k);
    const std::array<double, 2>& to = q(k + 1);
    const bool moves_r = std::fabs(to[0] - from[0]) > tol;
    const bool moves_z = std::fabs(to[1] - from[1]) > tol;
    if (moves_r && moves_z) {
      return fail(StairError::taper, as_given(k));
    }
    if (k % 2 == 0) {
      if (!moves_r) {
        return fail(StairError::not_stair, as_given(k));
      }
      continue;
    }
    if (moves_r || !moves_z) {
      return fail(StairError::not_stair, as_given(k));
    }
    if (!(to[1] - from[1] > 0.0)) {
      return fail(StairError::backwards, as_given(k));
    }
    if (!(from[0] > tol)) {
      return fail(StairError::bad_radius, as_given(k));
    }
  }

  StairResult out;
  out.z0 = q(0)[1];
  for (std::size_t j = 0; 2 * j + 2 < n; ++j) {
    const std::array<double, 2>& start = q(2 * j + 1);
    out.steps.push_back(cad::ops::ShaftStep{start[0], q(2 * j + 2)[1] - start[1]});
  }
  return out;
}

}  // namespace cad::model
