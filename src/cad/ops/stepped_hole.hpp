// stepped_hole.hpp — counterbored_hole: a counterbored hole (D-025), cut as two recesses in order.
//
// What a counterbored hole is. A wide, shallow round recess — the counterbore, where a cap screw's
// head sits — with a narrower, deeper hole in the middle of its floor. An M5 cap screw's counterbore
// is hole radius 2.75, depth 15, counterbore radius 4.75, counterbore depth 5.5 (all in mm).
//
// Both depths are measured from the face the counterbore opens in, so the hole's own cut is
// depth - counterbore_depth deep.
//
// The order of the two cuts, and why. The counterbore goes first: round_hole finds the face at the
// top of the body, which is where the counterbore opens. The hole opens in the counterbore's floor,
// which is not at the top, so round_hole could not find it; it is cut into that seat directly with
// check_recess and add_recess.
//
// Where the centre comes from. The hole's centre is read from the circle of the seat's rim — the
// circle edge of the counterbore's floor — and projected into the seat's own (u, v). It is not
// computed again from `center`, so the hole is on the counterbore's axis by construction, in the
// seat's frame.
//
// What in_hole means. false says the failure was in the arguments or in the counterbore, true says
// it was in the hole in the counterbore's floor, so the caller can name the right size in a message.
//
// Known limit: check_recess judges a round recess by its bounding square, so the hole's radius must
// be under about 0.7 of the counterbore's. Standard cap-screw counterbores fit.
//
// Cost: round_hole's plus check_recess's and add_recess's.
//
// Thread safety: reads its arguments only; the result owns its body. No hidden tolerance — tol is
// the caller's.
#pragma once

#include <array>
#include <cmath>
#include <utility>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// What counterbored_hole stopped on, or success. On failure body, counterbore and hole are empty —
// also when the counterbore was cut and the hole was refused — and face, ring, placement or build
// hold the step that refused.
struct SteppedHoleResult {
  RecessOpError error = RecessOpError::none;
  bool in_hole = false;         // false: the arguments or the counterbore; true: the hole in its floor
  cad::topo::Body body;         // the body after both cuts; empty on failure
  cad::topo::FaceId face{};     // the face the counterbore was cut into
  RecessTopology counterbore;   // what the counterbore's cut made: walls[0] its wall, floor the seat
  RecessTopology hole;          // what the hole's cut made: walls[0] its wall, floor its floor
  cad::geom::RingError ring = cad::geom::RingError::none;
  PlacementCheck placement{};
  RecessError build = RecessError::none;
};

// Cut a counterbored hole: the counterbore of radius `counterbore_radius` and depth
// `counterbore_depth` into the face at the top of `body` along `access`, then the hole of radius
// `radius` and depth `depth` into the middle of the counterbore's floor. `center` is the profile-axis
// centre of the counterbore, as in round_hole. Every length is in mm; both depths are measured from
// the face the counterbore opens in, so the hole's own cut is depth - counterbore_depth deep. tol is
// the caller's tolerance and must be finite and > 0.
//
// The checks run in a fixed order and the first failure returns: tol (bad_tolerance); the depths
// (bad_depth, which also refuses a NaN or infinity in depth or counterbore_depth); the radii (ring
// with ring = bad_radius, which also refuses a NaN or infinity in counterbore_radius or a radius of
// +infinity); the counterbore's cut (its error, with its face, ring, placement and build); the
// centre and ring of the hole (ring); check_recess on the seat (placement); add_recess on the seat
// (build). in_hole is true from the point the counterbore is cut.
//
// Reads body, access, center, radius, depth, counterbore_radius, counterbore_depth and tol only; the
// result holds its own body.
inline SteppedHoleResult counterbored_hole(const cad::topo::Body& body, cad::math::Vec3 access,
                                           std::array<double, 2> center, double radius, double depth,
                                           double counterbore_radius, double counterbore_depth,
                                           double tol) {
  namespace g = cad::geom;
  namespace t = cad::topo;
  SteppedHoleResult res;

  // 1. the tolerance.
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    res.error = RecessOpError::bad_tolerance;
    return res;
  }
  // 2. the depths. A NaN fails its comparison; nothing is greater than +infinity.
  if (!std::isfinite(depth) || !(counterbore_depth > 0.0) || !(depth > counterbore_depth)) {
    res.error = RecessOpError::bad_depth;
    return res;
  }
  // 3. the radii.
  if (!std::isfinite(counterbore_radius) || !(radius > 0.0) || !(counterbore_radius > radius)) {
    res.error = RecessOpError::ring;
    res.ring = g::RingError::bad_radius;
    return res;
  }
  // 4. the counterbore, into the face at the top of the body.
  RecessOpResult cb = round_hole(body, access, center, counterbore_radius, counterbore_depth, tol);
  if (cb.error != RecessOpError::none) {
    res.error = cb.error;
    res.face = cb.face;
    res.ring = cb.ring;
    res.placement = cb.placement;
    res.build = cb.build;
    return res;
  }

  // 5. the hole's ring, centred on the counterbore's axis in the seat's own frame.
  res.in_hole = true;
  res.face = cb.face;
  const t::FaceId seat = cb.topo.floor;
  const g::Plane P = cb.body.planes[t::at(cb.body, seat).surface.index];
  const t::EdgeId rim = cb.topo.bottom_edges[0];
  const cad::math::Point3 o = cb.body.circles[t::at(cb.body, rim).curve.index].frame.origin;
  const std::array<double, 2> uv = g::project(P, o);
  const g::RingResult rr = g::circle_ring(g::Point2{uv[0], uv[1]}, radius);
  if (rr.error != g::RingError::none) {
    res.error = RecessOpError::ring;
    res.ring = rr.error;
    return res;
  }
  // The hole's own depth, measured from the seat rather than the face.
  const double hole_depth = depth - counterbore_depth;
  // 6. may it be cut there?
  const PlacementCheck pc = check_recess(cb.body, seat, rr.ring, hole_depth, tol);
  if (pc.error != PlacementError::none) {
    res.error = RecessOpError::placement;
    res.placement = pc;
    return res;
  }
  // 7. the cut. cb.body is this function's own copy, so it may be changed in place.
  const RecessBuild rb = add_recess(cb.body, seat, rr.ring, hole_depth);
  if (rb.error != RecessError::none) {
    res.error = RecessOpError::build;
    res.build = rb.error;
    return res;
  }
  // 8. success.
  res.body = std::move(cb.body);
  res.counterbore = cb.topo;
  res.hole = rb.topo;
  return res;
}

}  // namespace cad::ops
