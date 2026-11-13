// pocket.hpp — pocket: the body after a rectangular pocket `depth` millimetres deep is cut from the
// side a setup's access direction points to (T-125). SPEC §0:
//
//   setup top { access +Z }
//   op pocket "cable_slot" {
//     setup top
//     profile rect(center: (50, 30), size: (40, 12))
//     depth 8
//   }
//
// — after top_face the top of that stock is at Z = 19 and cable_slot cuts 8 down from there, so
// cable_slot.floor is at Z = 11. This is the process-native op of SPEC §4.1 and item 8 ("pocket
// (polygonal profile in phase 1)") of docs/algorithms/booleans.md "Phase 1 data and tasks".
// Header-only, like the ops it calls.
//
// Phase 1 cuts square corners. A corner_radius needs cylindrical faces — booleans phase 2 — and is a
// later task.
//
// The method: subtract a tool body with boolean_op (T-117), the same way face_mill (T-123) does. The
// tool is the prism over the rectangle, from the cut level to the margin past the body's extreme along
// the access direction, the margin being detail::margin(box), the body's largest extent. make_prism
// numbers the tool's faces: face 1 is its base, at the cut level, and gives the floor; faces 2 to 5 are
// its sides and give the walls; face 0 is its far end, which sits the margin outside the body and so
// takes no part in the result.
//
// Why oversized. As for face_mill: phase 1 of the boolean needs the two operands in generic position —
// no vertex of one on a face of the other, no edge-edge contact, no coplanar pair
// (docs/algorithms/booleans.md "Phase 1"). With the margin the only part of the tool that can meet the
// body is its sides and its base; the far end is clear of the body on the accessed side.
//
// The profile plane and the depth reference come from docs/decisions/D-012. The profile's (u, v) are
// the two part axes other than the access axis, in x, y, z order (detail::profile_axes): ±Z gives
// (x, y), ±Y gives (x, z), ±X gives (y, z), the same for + and - access, so `center: (50, 30)` is
// x = 50, y = 30 under any of the six. The depth is measured from the body's extreme along the access
// direction at the time the op runs — the largest coordinate on that axis for + access, the smallest
// for - access — which is why the SPEC §0 trace reads 8 down from the face-milled top at Z = 19 rather
// than from the original top at Z = 20.
//
// Why the corner order depends on the access direction. make_prism wants its base anticlockwise seen
// from the side its height points to, and the height here is along the access direction. Whether the
// corners (u0, v0), (u1, v0), (u1, v1), (u0, v1) turn anticlockwise seen from there depends on whether
// (u, v, access) is a right-handed frame, which detail::profile_keeps_order answers; the two corners
// are swapped for the other three directions.
//
// The floor and the walls. In the result, `floor` is the faces whose source is the tool's face 1 and
// `walls` those whose source is one of its faces 2 to 5, both ascending. A naming task turns them into
// the `cable_slot.floor` and `cable_slot.wall[...]` roles of SPEC §3.1.1.
//
// Why a pocket that cuts nothing is an error. A pocket whose profile misses the body leaves the body
// unchanged; an op with no effect is a mistake in the part file, and its names would point at nothing,
// so the call reports no_cut instead of returning a body with no floor and no walls.
//
// What phase 1 refuses. A wall or the floor in the plane of an existing face of the body puts the two
// operands in a coplanar pair, which the boolean refuses; its error is passed on as
// PocketError::boolean rather than worked around here.
//
// The check order is fixed: bad_tolerance, bad_depth, bad_access, bad_profile, no_vertices, too_deep,
// tool, boolean, no_cut. An input can break several rules at once and a caller that only gets one
// reason must always get the same one. The tolerance and depth come first because every later
// comparison is against them.
//
// Cost: boolean_op's, plus O(V) for the vertex box, for V vertices of the body.
//
// Thread safety: reads body, access, center, size, depth and tol only, so concurrent calls on one const
// body are safe.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <utility>, <vector>, "cad/math/box3.hpp",
// "cad/math/point3.hpp", "cad/math/vec3.hpp", "cad/ops/boolean.hpp", "cad/ops/face_mill.hpp",
// "cad/ops/prism.hpp" and "cad/topo/body.hpp".
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/boolean.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why pocket stopped. none on success.
enum class PocketError : std::uint8_t {
  none,
  bad_tolerance,  // !(std::isfinite(tol) && tol > 0.0)
  bad_depth,      // !(std::isfinite(depth) && depth > 0.0)
  bad_access,     // not one of the six exact axis unit vectors (detail::access_axis)
  bad_profile,    // a center component not finite, or a size component not finite and > 0
  no_vertices,    // the body has no live vertex
  too_deep,       // depth is not less than the body's extent along the access axis
  tool,           // make_prism failed on the tool (tool = its error); not expected after the checks
  boolean,        // boolean_op failed (boolean = its error), e.g. a wall or floor in a face's plane
  no_cut,         // the result has no face from the tool: the pocket misses the body
};

// On success error == none, body the pocketed body, source[f] the source of its face f (boolean_op's:
// which 0 the input body, which 1 the tool), floor the faces whose source is the tool's face 1 and walls
// those whose source is one of the tool's faces 2 to 5, both ascending. On failure body, source, floor
// and walls are empty, and tool or boolean holds the error of that step (none otherwise).
struct PocketResult {
  PocketError error = PocketError::none;
  cad::topo::Body body;
  std::vector<FaceSource> source;
  std::vector<std::uint32_t> floor;
  std::vector<std::uint32_t> walls;
  PrismError tool = PrismError::none;
  BooleanError boolean = BooleanError::none;
};

namespace detail {

// The part axes (0 x, 1 y, 2 z) of the profile's u and v for access along `axis` (D-012):
// axis 0: {1, 2}; axis 1: {0, 2}; axis 2: {0, 1}.
inline std::array<std::uint8_t, 2> profile_axes(std::uint8_t axis) noexcept {
  switch (axis) {
  case 0u:
    return {1u, 2u};
  case 1u:
    return {0u, 2u};
  default:
    return {0u, 1u};
  }
}

// Whether the rectangle's corners (u0, v0), (u1, v0), (u1, v1), (u0, v1) run anticlockwise seen from
// the access direction, so make_prism can take them in that order with the height along the access
// direction: true for +X, -Y and +Z, false for -X, +Y and -Z (axis == 1 ? !positive : positive).
inline bool profile_keeps_order(std::uint8_t axis, bool positive) noexcept {
  return axis == 1u ? !positive : positive;
}

}  // namespace detail

// The body after the pocket: the rectangular profile `size` across, centred on `center` (the two
// profile coordinates of D-012), cut `depth` mm from the side `access` points to, at linear tolerance
// tol. access must be one of the six exact axis unit vectors; the depth is measured from the body's
// extreme along that axis.
//
// Steps, the first failure ending the call:
//   1. bad_tolerance; 2. bad_depth;
//   3. bad_access unless detail::access_axis(access, axis, positive);
//   4. for i = 0, 1: bad_profile unless std::isfinite(center[i]) and std::isfinite(size[i]) &&
//      size[i] > 0.0;
//   5. box = expanded over the points of the live vertices, from Box3{}; no_vertices if is_empty(box);
//   6. lo, hi = box.lo and box.hi on `axis`; too_deep unless depth < hi - lo;
//   7. m = detail::margin(box); c = positive ? hi - depth : lo + depth (the cut level);
//      h = positive ? (hi + m) - c : (lo - m) - c (the tool's height along the axis, signed);
//      (a, b) = detail::profile_axes(axis); u0 = center[0] - size[0] * 0.5, u1 = center[0] +
//      size[0] * 0.5, v0 and v1 the same with index 1;
//      base = the points (u0, v0), (u1, v0), (u1, v1), (u0, v1), each with coordinate `axis` = c,
//      coordinate a = its u and coordinate b = its v; when !detail::profile_keeps_order(axis,
//      positive), swap base[1] and base[3];
//      p = make_prism(base, the vector with coordinate `axis` = h and the others 0.0, tol); error: tool
//      with p.error;
//   8. r = boolean_op(body, p.body, BooleanOp::subtract, tol); error: boolean with r.error;
//   9. body = r.body, source = r.source (move them); for each f in order with source[f].which == 1:
//      face index 1 goes to floor, face index >= 2 to walls;
//  10. no_cut (with everything empty again) when floor and walls are both empty.
// Preconditions: body is valid with planar faces (boolean_op's). Cost: boolean_op's. Thread safety:
// reads body only.
inline PocketResult pocket(const cad::topo::Body& body, cad::math::Vec3 access,
                           std::array<double, 2> center, std::array<double, 2> size, double depth,
                           double tol) {
  PocketResult res;

  // 1. the tolerance.
  if (!(std::isfinite(tol) && tol > 0.0)) {
    res.error = PocketError::bad_tolerance;
    return res;
  }
  // 2. the depth.
  if (!(std::isfinite(depth) && depth > 0.0)) {
    res.error = PocketError::bad_depth;
    return res;
  }
  // 3. the access direction.
  std::uint8_t axis = 0;
  bool positive = false;
  if (!detail::access_axis(access, axis, positive)) {
    res.error = PocketError::bad_access;
    return res;
  }
  // 4. the profile.
  const double cprof[2] = {center[0], center[1]};
  const double sprof[2] = {size[0], size[1]};
  for (std::size_t i = 0; i < 2; ++i) {
    if (!std::isfinite(cprof[i])) {
      res.error = PocketError::bad_profile;
      return res;
    }
    if (!(std::isfinite(sprof[i]) && sprof[i] > 0.0)) {
      res.error = PocketError::bad_profile;
      return res;
    }
  }
  // 5. the box of the live vertices.
  cad::math::Box3 box{};
  for (const cad::topo::Vertex& v : body.vertices) {
    if (v.alive)
      box = cad::math::expanded(box, v.point);
  }
  if (cad::math::is_empty(box)) {
    res.error = PocketError::no_vertices;
    return res;
  }
  // Coordinate k of a point (0 x, 1 y, 2 z).
  auto coord = [](cad::math::Point3& p, std::uint8_t k) -> double* {
    switch (k) {
    case 0u:
      return &p.x;
    case 1u:
      return &p.y;
    default:
      return &p.z;
    }
  };
  // 6. the depth must leave some material.
  const double lo = *coord(box.lo, axis);
  const double hi = *coord(box.hi, axis);
  if (!(depth < hi - lo)) {
    res.error = PocketError::too_deep;
    return res;
  }
  // 7. the tool: the prism over the rectangle, from the cut level past the body's top.
  const double m = detail::margin(box);
  const double cut = positive ? hi - depth : lo + depth;
  const double h = positive ? (hi + m) - cut : (lo - m) - cut;
  const std::array<std::uint8_t, 2> ab = detail::profile_axes(axis);
  const double u0 = center[0] - size[0] * 0.5;
  const double u1 = center[0] + size[0] * 0.5;
  const double v0 = center[1] - size[1] * 0.5;
  const double v1 = center[1] + size[1] * 0.5;
  const double uv[4][2] = {{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
  std::array<cad::math::Point3, 4> base{};
  for (std::size_t k = 0; k < 4; ++k) {
    base[k] = cad::math::Point3{0.0, 0.0, 0.0};
    *coord(base[k], axis) = cut;
    *coord(base[k], ab[0]) = uv[k][0];
    *coord(base[k], ab[1]) = uv[k][1];
  }
  if (!detail::profile_keeps_order(axis, positive))
    std::swap(base[1], base[3]);
  cad::math::Vec3 height{0.0, 0.0, 0.0};
  if (axis == 0u)
    height.x = h;
  else if (axis == 1u)
    height.y = h;
  else
    height.z = h;
  const PrismBuild p = make_prism(
      std::vector<cad::math::Point3>(base.begin(), base.end()), height, tol);
  if (p.error != PrismError::none) {
    res.error = PocketError::tool;
    res.tool = p.error;
    return res;
  }
  // 8. subtract it.
  BooleanResult r = boolean_op(body, p.body, BooleanOp::subtract, tol);
  if (r.error != BooleanError::none) {
    res.error = PocketError::boolean;
    res.boolean = r.error;
    return res;
  }
  // 9. the result, its floor and its walls.
  res.body = std::move(r.body);
  res.source = std::move(r.source);
  for (std::size_t f = 0; f < res.source.size(); ++f) {
    if (res.source[f].which != 1)
      continue;
    if (res.source[f].face.index == 1u)
      res.floor.push_back(static_cast<std::uint32_t>(f));
    else if (res.source[f].face.index >= 2u)
      res.walls.push_back(static_cast<std::uint32_t>(f));
  }
  // 10. a pocket that cut nothing is an error.
  if (res.floor.empty() && res.walls.empty()) {
    res = PocketResult{};
    res.error = PocketError::no_cut;
    return res;
  }
  return res;
}

}  // namespace cad::ops
