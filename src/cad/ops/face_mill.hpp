// face_mill.hpp — face_mill: the body left after a face mill takes `depth` millimetres off the side of
// a body that a setup's access direction points to (T-123). SPEC §0:
//
//   process mill_3axis { stock block(100, 60, 20) }
//   setup top { access +Z }
//   op face_mill "top_face" { setup top; depth 1 }
//
// — a 20 mm-tall stock with a 1 mm face mill leaves top_face.floor at Z = 19. This is the process-native
// op of SPEC §4.1 and item 8 ("Bracket ops on top: face_mill ...") of docs/algorithms/booleans.md
// "Phase 1 data and tasks". Header-only, like the ops it calls.
//
// The method: subtract a slab — an axis-aligned box — from the body with boolean_op (T-117). The slab
// covers everything within `depth` of the accessed side (detail::slab_box) and reaches past the body on
// every other side by a margin m, the body's largest extent (detail::margin).
//
// Why oversized. Phase 1 of the boolean needs the two operands in generic position: no vertex of one on
// a face of the other, no edge-edge contact, no coplanar pair (docs/algorithms/booleans.md "Phase 1").
// With m large enough, the only faces of the slab that meet the body are the cut plane and — on the far
// side — the same plane at the other extreme; the slab's other faces are far outside the body and take
// no part in the result. Where the cut plane itself runs through a vertex of the body or along the plane
// of one of its faces, the two are not in generic position; that is a cut the boolean refuses, and its
// error is passed on as FaceMillError::boolean rather than worked around here.
//
// Why the margin is the largest extent. Any positive amount that clears the body would do; one fixed
// formula — the largest of the three extents — gives the same slab and therefore the same bits in every
// build and at any thread count (docs/decisions/D-004).
//
// The floor. The floor of the cut is the slab's cut face, and in the result it is exactly the faces
// whose source is the slab: boolean_op's source[f].which == 1. face_mill returns them in ascending face
// order as `floor`; a later naming task turns them into the `top_face.floor` role of SPEC §3.1.1.
//
// Why the depth must be less than the body's extent along the access axis. A depth equal to or greater
// than that extent is a mill that removes the whole body, which leaves nothing to build a body from;
// such a call is refused with too_deep.
//
// The check order is fixed: bad_tolerance, bad_depth, bad_access, no_vertices, too_deep, slab, boolean.
// An input can break several rules at once and a caller that only gets one reason must always get the
// same one. The tolerance and depth come first because every later comparison is against them.
//
// Cost: boolean_op's, plus O(V) for the vertex box, for V vertices of the body.
//
// Thread safety: reads body, access, depth and tol only, so concurrent calls on one const body are safe.
//
// Only <cmath>, <cstddef>, <cstdint>, <utility>, <vector>, "cad/math/box3.hpp",
// "cad/math/point3.hpp", "cad/math/vec3.hpp", "cad/ops/boolean.hpp", "cad/ops/prism.hpp" and
// "cad/topo/body.hpp".
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/boolean.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why face_mill stopped. none on success.
enum class FaceMillError : std::uint8_t {
  none,
  bad_tolerance,  // !(std::isfinite(tol) && tol > 0.0)
  bad_depth,      // !(std::isfinite(depth) && depth > 0.0)
  bad_access,     // access is not one of the six exact axis unit vectors (detail::access_axis)
  no_vertices,    // the body has no live vertex
  too_deep,       // depth is not less than the body's extent along the access axis
  slab,           // make_prism failed on the slab (slab = its error); not expected after the checks
  boolean,        // boolean_op failed (boolean = its error), e.g. a cut in the plane of a face
};

// On success error == none, body the milled body, source[f] the source of its face f (boolean_op's:
// which 0 a face of the input body, which 1 a face of the slab) and floor the faces with
// source[f].which == 1 in ascending order. On failure body, source and floor are empty, and slab or
// boolean holds the error of that step (none otherwise).
struct FaceMillResult {
  FaceMillError error = FaceMillError::none;
  cad::topo::Body body;
  std::vector<FaceSource> source;
  std::vector<std::uint32_t> floor;
  PrismError slab = PrismError::none;
  BooleanError boolean = BooleanError::none;
};

namespace detail {

// True when c equals v exactly, written without == (-Wfloat-equal): !(c < v || c > v). False for a NaN
// c, so a NaN never matches the constants access_axis compares against.
inline bool exactly(double c, double v) noexcept { return !(std::isnan(c) || c < v || c > v); }

// Whether a is one of the six exact axis unit vectors. For k = 0, 1, 2 (x, y, z) in order: a component
// equal (exactly) to 1.0 or -1.0 counts as found, axis = k, positive = (component > 0.0); any other
// component that is not exactly 0.0 returns false at once (-0.0 is 0.0). The result is found == 1, so
// two found components and none both fail. axis and positive are written only for a found component,
// which for a true result is the one; a false result leaves them as the caller passed them.
inline bool access_axis(cad::math::Vec3 a, std::uint8_t& axis, bool& positive) noexcept {
  const double c[3] = {a.x, a.y, a.z};
  int found = 0;
  std::uint8_t found_axis = 0;
  bool found_positive = false;
  for (std::uint8_t k = 0; k < 3; ++k) {
    if (exactly(c[k], 1.0) || exactly(c[k], -1.0)) {
      found_axis = k;
      found_positive = c[k] > 0.0;
      ++found;
    } else if (!exactly(c[k], 0.0)) {
      return false;
    }
  }
  if (found != 1)
    return false;
  axis = found_axis;
  positive = found_positive;
  return true;
}

// How far a tool reaches past the body (the pocket op, T-125, uses it too): the largest extent of box.
// ex, ey, ez = hi - lo on each axis; m = ex, then m = ey if ey > m, then m = ez if ez > m; return m.
// Meaningless for an empty box, whose hi - lo is -infinity - infinity.
inline double margin(const cad::math::Box3& box) noexcept {
  const double ex = box.hi.x - box.lo.x;
  const double ey = box.hi.y - box.lo.y;
  const double ez = box.hi.z - box.lo.z;
  double m = ex;
  if (ey > m)
    m = ey;
  if (ez > m)
    m = ez;
  return m;
}

// The slab for a body with vertex box `box`, milled `depth` from the side `axis` / `positive` faces:
//   m = margin(box); s.lo = box.lo - (m, m, m) and s.hi = box.hi + (m, m, m), component by component.
//   Then on `axis` only (0 x, 1 y, 2 z): positive: s.lo = box.hi - depth; otherwise
//   s.hi = box.lo + depth. `axis` comes from detail::access_axis, so it is 0, 1 or 2; any other value
//   is taken as 2.
inline cad::math::Box3 slab_box(const cad::math::Box3& box, std::uint8_t axis, bool positive,
                                double depth) noexcept {
  const double m = margin(box);
  cad::math::Point3 lo{box.lo.x - m, box.lo.y - m, box.lo.z - m};
  cad::math::Point3 hi{box.hi.x + m, box.hi.y + m, box.hi.z + m};
  double* bound = nullptr;
  double ref = 0.0;
  switch (axis) {
  case 0u:
    bound = positive ? &lo.x : &hi.x;
    ref = positive ? box.hi.x : box.lo.x;
    break;
  case 1u:
    bound = positive ? &lo.y : &hi.y;
    ref = positive ? box.hi.y : box.lo.y;
    break;
  default:
    bound = positive ? &lo.z : &hi.z;
    ref = positive ? box.hi.z : box.lo.z;
    break;
  }
  *bound = positive ? ref - depth : ref + depth;
  return cad::math::Box3{lo, hi};
}

}  // namespace detail

// The body after a face mill of `depth` mm from the side `access` points to.
inline FaceMillResult face_mill(const cad::topo::Body& body, cad::math::Vec3 access, double depth,
                                double tol) {
  FaceMillResult res;

  // 1. the tolerance.
  if (!(std::isfinite(tol) && tol > 0.0)) {
    res.error = FaceMillError::bad_tolerance;
    return res;
  }
  // 2. the depth.
  if (!(std::isfinite(depth) && depth > 0.0)) {
    res.error = FaceMillError::bad_depth;
    return res;
  }
  // 3. the access direction.
  std::uint8_t axis = 0;
  bool positive = false;
  if (!detail::access_axis(access, axis, positive)) {
    res.error = FaceMillError::bad_access;
    return res;
  }
  // 4. the box of the live vertices.
  cad::math::Box3 box{};
  for (const cad::topo::Vertex& v : body.vertices) {
    if (v.alive)
      box = cad::math::expanded(box, v.point);
  }
  if (cad::math::is_empty(box)) {
    res.error = FaceMillError::no_vertices;
    return res;
  }
  // 5. the depth must leave some material.
  double extent = 0.0;
  switch (axis) {
  case 0u:
    extent = box.hi.x - box.lo.x;
    break;
  case 1u:
    extent = box.hi.y - box.lo.y;
    break;
  default:
    extent = box.hi.z - box.lo.z;
    break;
  }
  if (!(depth < extent)) {
    res.error = FaceMillError::too_deep;
    return res;
  }
  // 6. the slab.
  const cad::math::Box3 s = detail::slab_box(box, axis, positive, depth);
  const PrismBuild p = make_prism(
      {cad::math::Point3{s.lo.x, s.lo.y, s.lo.z}, cad::math::Point3{s.hi.x, s.lo.y, s.lo.z},
       cad::math::Point3{s.hi.x, s.hi.y, s.lo.z}, cad::math::Point3{s.lo.x, s.hi.y, s.lo.z}},
      cad::math::Vec3{0.0, 0.0, s.hi.z - s.lo.z}, tol);
  if (p.error != PrismError::none) {
    res.error = FaceMillError::slab;
    res.slab = p.error;
    return res;
  }
  // 7. subtract it.
  BooleanResult r = boolean_op(body, p.body, BooleanOp::subtract, tol);
  if (r.error != BooleanError::none) {
    res.error = FaceMillError::boolean;
    res.boolean = r.error;
    return res;
  }
  // 8. the result and its floor.
  res.body = std::move(r.body);
  res.source = std::move(r.source);
  for (std::size_t f = 0; f < res.source.size(); ++f) {
    if (res.source[f].which == 1)
      res.floor.push_back(static_cast<std::uint32_t>(f));
  }
  return res;
}

}  // namespace cad::ops
