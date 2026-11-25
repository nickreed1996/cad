// A countersunk hole: a drilled round hole whose mouth is widened by a cone (D-026).
//
// A countersunk (flat-head) hole is two features in one. `round_hole` cuts the drilled hole, and
// `add_countersink` (T-303) turns the top of that hole's wall into a cone that sinks a screw head
// below the face. countersunk_hole below does the three steps a caller would otherwise do by hand,
// in the order that reports the useful failure.
//
// Example — an M5 flat-head screw: hole radius 2.75 mm, depth 15 mm, countersink radius 5.2 mm at
// half angle pi / 4. The cone is then (5.2 - 2.75) / tan(pi / 4) = 2.45 mm high.
//
// The three steps, in order:
//   1. the mouth test: round_hole of the countersink's radius, as deep as the cone is high;
//   2. the hole: round_hole of the hole's radius and depth, into the ORIGINAL body;
//   3. the cone: add_countersink on the hole the second step cut.
// The mouth test is step 1 because nothing is checked on the cone itself (D-026 item 4): a round
// recess of the countersink's radius as deep as the cone is high contains the cone, so where that
// recess may be cut the cone is clear of the face's edges and of every other face by the test every
// recess gets. It is conservative by the volume between that cylinder and the cone. The hole is cut
// into the original body, not into the test's result, which is thrown away.
// Steps 3 and 4 of countersunk_hole repeat add_countersink's two angle tests and step 5 its depth
// test, so a bad angle or a hole too shallow for its countersink is reported before the body is read.
//
// `half_angle` is the angle between the axis and the cone's side — HALF the included angle a drawing
// gives: pi / 4 for a 90 degree countersink.
//
// A failure's `in_sink` says which size to name in a message: true when the countersink refused,
// false when the arguments or the hole did.
//
// Cost: two round_hole calls and one add_countersink. Thread safety: reads its arguments only and
// the result owns its body, so calls sharing a body are safe. Tolerances: only the caller's tol,
// never a hidden constant. Reproducibility: the cone's height uses std::tan, which is the platform's
// and agrees only within a tolerance (D-004).
#pragma once

#include <array>
#include <cmath>
#include <numbers>
#include <utility>

#include "cad/geom/ring2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/countersink.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// What countersunk_hole returned. On success error is none and in_sink false; on failure error names
// the step that refused, body and hole are empty, and only sink.error is set (never its handles or
// its height).
struct CountersunkHoleResult {
  RecessOpError error = RecessOpError::none;
  bool in_sink = false;      // on failure: true when the countersink refused, false when the
                             // arguments or the hole did; false on success
  cad::topo::Body body;      // the body after the cut; empty on failure
  cad::topo::FaceId face{};  // the face the hole opens in
  RecessTopology hole;       // what round_hole made: walls[0] is now the cone, floor the floor
  CountersinkBuild sink;     // what add_countersink made: cone, bore, edge, vertex, height
  cad::geom::RingError ring = cad::geom::RingError::none;
  PlacementCheck placement{};
  RecessError build = RecessError::none;
};

// Cut a countersunk hole: a round hole of `radius` and `depth` whose mouth is widened to
// `sink_radius` by a cone at `half_angle`. `body` is read, not changed; `access` the direction away
// from the material; `center` the hole's centre in the face's own coordinates, mm; `radius` and
// `depth` the hole's radius and depth, mm; `sink_radius` the countersink's radius at the face, mm,
// which must be more than tol wider than `radius`; `half_angle` the angle in radians between the
// axis and the cone's side (half the included angle a drawing gives); `tol` the caller's length
// tolerance, mm. Lengths in mm, the angle in radians.
//
// Returns after the first check that fails: bad_tolerance for a tol that is not finite and positive;
// ring with RingError::bad_radius for a radius or sink_radius that is unusable; build with
// CountersinkError::bad_angle for an angle outside ]0, pi / 2[ or a cone no higher than tol;
// bad_depth when the hole is not deeper than the cone by more than tol; then whatever the mouth test
// (in_sink true) or the hole (in_sink false) reported; build if add_countersink still refuses. On
// success error is none, body the cut body, face the face it opens in, hole the topology the cut
// made and sink the cone's. On failure body and hole are empty and sink holds only its error.
// Not noexcept: the body's vectors may allocate.
inline CountersunkHoleResult countersunk_hole(const cad::topo::Body& body, cad::math::Vec3 access,
                                              std::array<double, 2> center, double radius,
                                              double depth, double sink_radius, double half_angle,
                                              double tol) {
  CountersunkHoleResult out{};

  if (!std::isfinite(tol) || !(tol > 0.0)) {
    out.error = RecessOpError::bad_tolerance;
    return out;
  }
  if (!std::isfinite(sink_radius) || !(radius > 0.0) || !(sink_radius - radius > tol)) {
    out.error = RecessOpError::ring;
    out.ring = cad::geom::RingError::bad_radius;
    return out;
  }
  if (!(half_angle > 0.0) || !(half_angle < std::numbers::pi / 2.0)) {
    out.error = RecessOpError::build;
    out.in_sink = true;
    out.sink.error = CountersinkError::bad_angle;
    return out;
  }
  const double h = (sink_radius - radius) / std::tan(half_angle);
  if (!(h > tol)) {
    out.error = RecessOpError::build;
    out.in_sink = true;
    out.sink.error = CountersinkError::bad_angle;
    return out;
  }
  if (!std::isfinite(depth) || !(depth - h > tol)) {
    out.error = RecessOpError::bad_depth;
    return out;
  }

  // Step 1 is a test only; its body is thrown away and the hole is cut into the original.
  const RecessOpResult mouth = round_hole(body, access, center, sink_radius, h, tol);
  if (mouth.error != RecessOpError::none) {
    out.error = mouth.error;
    out.in_sink = true;
    out.face = mouth.face;
    out.ring = mouth.ring;
    out.placement = mouth.placement;
    out.build = mouth.build;
    return out;
  }

  RecessOpResult hole = round_hole(body, access, center, radius, depth, tol);
  if (hole.error != RecessOpError::none) {
    out.error = hole.error;
    out.face = hole.face;
    out.ring = hole.ring;
    out.placement = hole.placement;
    out.build = hole.build;
    return out;
  }

  const CountersinkBuild sink = add_countersink(hole.body, hole.topo, sink_radius, half_angle, tol);
  if (sink.error != CountersinkError::none) {
    out.error = RecessOpError::build;
    out.in_sink = true;
    out.face = hole.face;
    out.sink.error = sink.error;
    return out;
  }

  out.sink = sink;
  out.body = std::move(hole.body);
  out.face = hole.face;
  out.hole = hole.topo;
  return out;
}

}  // namespace cad::ops
