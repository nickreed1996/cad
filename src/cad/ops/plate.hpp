// plate.hpp — plates (a prism with through holes) and check_plate_holes, the input checks for the
// holes of a plate (T-101). make_plate, the operation that builds one, comes next.
//
// What a plate is here. The prism make_prism builds over a base polygon, with the material of a hole
// removed all the way through along the prism's height, one hole polygon per hole. A hole is given
// like the base: 3D points in the base plane, in order around the hole, anticlockwise about the same
// normal as the base.
//
// What a valid hole is. At least 3 points, every coordinate finite; every edge (the closing edge
// included) longer than tol; an area (a fan normal longer than tol * tol); every point within tol of
// the base plane; a boundary that is a simple polygon once projected onto that plane; a turning
// direction that agrees with the base's about the base's normal. What a valid layout is is
// cad::math::check_holes' answer: every hole inside the base's boundary, no two boundaries with a
// common point, no hole inside another hole.
//
// Why the holes are checked against the base plane and projected with make_prism's frame. The plate is
// the prism over the base make_prism checked, whose plane is the one through base[0] along the base's
// fan normal and whose 2D coordinates are the ones its step 6b projects the base into. Using the same
// normal, the same plane and the same projection puts the base and the holes in one frame: how far off
// the plate's own plane a hole point is, is measured against the plane through base[0] that the prism
// gets, and check_holes is given the projected base and the projected holes — the same 2D coordinates
// make_prism tests the base in.
//
// Why the order of the checks is fixed, and why each hole is fully checked before the next (D-004). An
// input can break several rules at once, and a caller that only gets one reason must always get the
// same one. So for one hole the checks run in the order of the PlateHolesError enumerators, hole 0
// entirely before hole 1, and the layout of all holes is checked only after every hole passed its own
// checks — the way make_prism checks one base's rules in a fixed order.
//
// Why the precondition is not checked. make_prism(base, height, tol) succeeding for the plate's height
// implies everything step 1 needs: tol positive and finite, base at least 3 finite points, base fan
// normal longer than tol * tol, and base[1] - base[0] long enough for make_plane. make_plate calls
// make_prism first, so checking that here again would only report a second reason for what the caller
// already knows; step 1 dereferences the normal and the frame directly.
//
// Exactness. The 2D tests — cad::math::first_self_intersection and check_holes — are exact on the
// coordinates they are given (see cad/math/polygon_holes.hpp), but they are given projected
// coordinates and the projection rounds: a hole whose boundary only just meets or only just misses
// another within that rounding may be classified either way, as make_prism's step 6b says for the base.
//
// Cost: O(sum m) for the per-hole size, finiteness, edge, area and plane checks (m = a hole's point
// count), O(m^2) per hole for the simple-polygon check, plus check_holes for the layout. Allocates the
// projected points.
//
// Thread safety: reads its inputs only and keeps no state, so it is safe to call concurrently on
// distinct inputs and on shared read-only ones.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <optional>, <vector>, cad/geom/plane.hpp,
// cad/math/point2.hpp, cad/math/point3.hpp, cad/math/polygon2.hpp, cad/math/polygon_holes.hpp and
// cad/math/vec3.hpp.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/polygon2.hpp"
#include "cad/math/polygon_holes.hpp"
#include "cad/math/vec3.hpp"

namespace cad::ops {

// Why check_plate_holes refused the holes. none when they are valid. The checks run in the order of
// the enumerators for each hole (see check_plate_holes); the last four are the layout of all holes.
enum class PlateHolesError : std::uint8_t {
  none,
  too_few_points,    // holes[hole].size() < 3
  not_finite,        // a coordinate of a point of the hole is not finite (NaN or infinite)
  degenerate,        // an edge of the hole (closing edge included) is not longer than tol, or the
                     // hole's fan normal is not longer than tol * tol (no area)
  not_planar,        // a point of the hole is more than tol from the base plane
  self_intersecting, // the hole, projected onto the base plane, is not a simple polygon
  clockwise,         // the hole does not turn anticlockwise about the base's normal
  meets_outer,       // check_holes: hole_meets_outer
  outside,           // check_holes: hole_outside
  holes_meet,        // check_holes: holes_meet (hole < other)
  hole_in_hole,      // check_holes: hole_in_hole (hole inside other)
};

// The result: the error and the indices it is about. hole is the hole's index in `holes` (0 on none);
// other is 0 except for holes_meet and hole_in_hole, where it is the second hole, as check_holes
// reports it.
struct PlateHolesCheck {
  PlateHolesError error = PlateHolesError::none;
  std::size_t hole = 0;
  std::size_t other = 0;
};

namespace detail {

// The fan normal of p: N = sum over k = 1 .. n-2 of cross(p[k] - p[0], p[k+1] - p[0]), accumulated in
// that order from N = {0, 0, 0} (exactly make_prism's step 5 formula, so the bits agree with it). |N|
// is twice the area of a planar polygon; N points to the side p turns anticlockwise about. n < 3
// gives {0, 0, 0}.
inline cad::math::Vec3 fan_normal(const std::vector<cad::math::Point3>& p) noexcept {
  cad::math::Vec3 N{0.0, 0.0, 0.0};
  for (std::size_t k = 1; k + 1 < p.size(); ++k)
    N = N + cad::math::cross(p[k] - p[0], p[k + 1] - p[0]);
  return N;
}

}  // namespace detail

// Whether holes can be cut through the plate over base with tolerance tol.
//
// Precondition (not checked): make_prism(base, height, tol) succeeds for the plate's height; so tol is
// positive and finite, base has at least 3 finite points, and its fan normal is longer than tol * tol.
// Steps, in this order:
//   1. nhat = *normalized(detail::fan_normal(base), tol * tol);
//      frame = *make_plane(base[0], nhat, base[1] - base[0], 0.0)   (make_prism's step 6b frame).
//   2. For h = 0 .. holes.size()-1, with q = holes[h] and m = q.size(), every check of hole h before
//      hole h+1, the first that fails returning {error, h, 0}:
//      a. m < 3: too_few_points.
//      b. any coordinate of any point of q not finite (written !(isfinite(x) && isfinite(y) &&
//         isfinite(z))): not_finite.
//      c. any k = 0 .. m-1 with !(distance(q[k], q[(k + 1) % m]) > tol): degenerate.
//      d. N = detail::fan_normal(q); !normalized(N, tol * tol): degenerate.
//      e. any point p of q (q[0] included) with !(fabs(dot(p - base[0], nhat)) <= tol): not_planar.
//      f. uv = the points of q projected with project(frame, p), as Point2{c[0], c[1]};
//         first_self_intersection(uv) has a value: self_intersecting.
//      g. !(dot(N, nhat) > 0.0): clockwise.
//   3. The layout: check_holes(base projected the same way, the uv of every hole in order); map its
//      error to meets_outer, outside, holes_meet, hole_in_hole with its hole and other unchanged, or
//      return {none, 0, 0}.
// Inclusive and strict as make_prism: an edge of exactly tol is degenerate, a point exactly tol from
// the plane is planar. Reads its inputs only. Allocates the projected points.
// Cost: O(sum m) for steps 2a to 2e, O(m^2) per hole for 2f, plus check_holes.
inline PlateHolesCheck check_plate_holes(const std::vector<cad::math::Point3>& base,
                                         const std::vector<std::vector<cad::math::Point3>>& holes,
                                         double tol) {
  // 1. The base's normal and frame: the same ones make_prism derives for this base.
  const std::optional<cad::math::Vec3> nhat =
      cad::math::normalized(detail::fan_normal(base), tol * tol);
  const cad::geom::Plane frame =
      *cad::geom::make_plane(base[0], *nhat, base[1] - base[0], 0.0);

  // The (u, v) of every point of q in that frame, appended to `out`, which starts empty.
  const auto project_into = [&frame](const std::vector<cad::math::Point3>& q,
                                     std::vector<cad::math::Point2>& out) {
    out.reserve(q.size());
    for (const cad::math::Point3& p : q) {
      const std::array<double, 2> c = cad::geom::project(frame, p);
      out.push_back(cad::math::Point2{c[0], c[1]});
    }
  };

  std::vector<cad::math::Point2> outer;
  project_into(base, outer);
  std::vector<std::vector<cad::math::Point2>> uvs;
  uvs.reserve(holes.size());

  // 2. Every check of one hole before the next hole starts.
  for (std::size_t h = 0; h < holes.size(); ++h) {
    const std::vector<cad::math::Point3>& q = holes[h];
    const std::size_t m = q.size();

    // a. A hole is a polygon.
    if (m < 3)
      return {PlateHolesError::too_few_points, h, 0};

    // b. Every coordinate finite, written with ! and isfinite so a NaN or an infinite coordinate fails.
    for (const cad::math::Point3& p : q)
      if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)))
        return {PlateHolesError::not_finite, h, 0};

    // c. Every edge longer than tol, the closing edge included (strict: exactly tol is refused).
    for (std::size_t k = 0; k < m; ++k)
      if (!(cad::math::distance(q[k], q[(k + 1) % m]) > tol))
        return {PlateHolesError::degenerate, h, 0};

    // d. An area to hang a hole on (normalized is inclusive, so |N| of exactly tol * tol is refused).
    const cad::math::Vec3 N = detail::fan_normal(q);
    if (!cad::math::normalized(N, tol * tol))
      return {PlateHolesError::degenerate, h, 0};

    // e. Every point within tol of the base plane through base[0] (inclusive).
    for (const cad::math::Point3& p : q)
      if (!(std::fabs(cad::math::dot(p - base[0], *nhat)) <= tol))
        return {PlateHolesError::not_planar, h, 0};

    // f. The hole must be a simple polygon in the base plane. Its uv is kept for the layout.
    uvs.emplace_back();
    std::vector<cad::math::Point2>& uv = uvs.back();
    project_into(q, uv);
    if (cad::math::first_self_intersection(uv))
      return {PlateHolesError::self_intersecting, h, 0};

    // g. nhat points to the side the base turns anticlockwise about, so the hole must too.
    if (!(cad::math::dot(N, *nhat) > 0.0))
      return {PlateHolesError::clockwise, h, 0};
  }

  // 3. The layout of all holes against the base and against each other, in the same frame.
  const cad::math::HolesCheck layout = cad::math::check_holes(outer, uvs);
  PlateHolesError error = PlateHolesError::none;
  switch (layout.error) {
    case cad::math::HolesError::none:
      error = PlateHolesError::none;
      break;
    case cad::math::HolesError::hole_meets_outer:
      error = PlateHolesError::meets_outer;
      break;
    case cad::math::HolesError::hole_outside:
      error = PlateHolesError::outside;
      break;
    case cad::math::HolesError::holes_meet:
      error = PlateHolesError::holes_meet;
      break;
    case cad::math::HolesError::hole_in_hole:
      error = PlateHolesError::hole_in_hole;
      break;
  }
  return {error, layout.hole, layout.other};
}

}  // namespace cad::ops
