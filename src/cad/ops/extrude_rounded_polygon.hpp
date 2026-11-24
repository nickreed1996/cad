// cad/ops/extrude_rounded_polygon.hpp -- extrudes a polygon profile whose convex corners are
// rounded off a coordinate plane, and names every face of the solid by the file's points and edges.
//
// The pieces are rounded_polygon_ring (round the corners of a flat polygon) and make_ring_prism
// (build the solid over a ring on any plane). This joins them and does the naming.
//
//     L = (0,0) (60,0) (60,20) (20,20) (20,50) (0,50)        // point 4 is the reflex corner
//     extrude_rounded_polygon(L, 4.0, 2, 0.0, 5.0, 1e-6).roles
//     // end start corner[1] side[1] corner[2] side[2] corner[3] side[3] side[4] corner[5] side[5]
//     // corner[6] side[6]
//
// (u, v) is the profile coordinate, the same as for extrude_polygon: the part point is
// {offset, u, v} on axis 0 (the YZ plane), {u, offset, v} on axis 1 (XZ) and {u, v, offset} on
// axis 2 (XY). Only axis 1 swaps them: make_ring_prism needs a right-handed frame whose normal is
// +axis, and the frame whose normal is +Y runs Z then X, so on XZ the ring's x is v and its y is u.
//
// The rounded corners are the convex ones, the outside corners of the solid. A reflex corner stays
// sharp and gets no face of its own, so its point number never appears in a corner[...] name --
// point 4 above has corners for points 1, 2, 3, 5 and 6 only.
//
// Faces are numbered by the file's points and edges, not by the ring's order, because the same
// file read with its points the other way round, or on a plane that turns the winding, must give
// every face the same name. The ring is built anticlockwise in ring coordinates, so when the file
// winds the other way its corners run backwards (ring corner k sits on file point idx[k]) and each
// side is walked from its far end; the roles loop below turns both back into file numbers.
//
// Face order: end, start, then per ring corner its arc and the side leaving it.
// Cost: rounded_polygon_ring's O(n^2) over the profile points, then make_ring_prism over the ring.
// Thread safety: builds and returns new values, reads no shared state.
//
// D-015 (corner_radius), D-004 (the checks and the sums run in the fixed order written here).

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// The result of extrude_rounded_polygon. On success error == none, body is the solid and roles has
// one name per face; otherwise body and roles are empty. ring and prism carry the lower call's
// reason when error names that call, and are none otherwise.
struct ExtrudeRoundedPolygonResult {
  ExtrudeError error = ExtrudeError::none;
  cad::geom::RingError ring = cad::geom::RingError::none;
  RingPrismError prism = RingPrismError::none;
  cad::topo::Body body;
  std::vector<std::string> roles;
};

// Builds the solid of a polygon with rounded convex corners, extruded from a coordinate plane.
// points[i] is the profile point (u, v) in mm, in either winding, mapped to the part as described
// in the file header; radius is the corner radius in mm; axis is 0 (YZ), 1 (XZ) or 2 (XY); offset
// is the plane's coordinate in mm; height is the extrusion length in mm; tol is the tolerance in mm
// used for the ring and the prism. The checks run in this order and the first failure ends the
// call: tol, axis, offset, height, the ring (ExtrudeError::ring), the prism (ExtrudeError::prism).
// Returns the solid and one role per face: end, start, then per ring corner its arc corner[p] and
// the side leaving it side[e], both numbered by the file's points and edges. A corner radius that
// does not fit the polygon is the ring's bad_radius or too_round.
inline ExtrudeRoundedPolygonResult extrude_rounded_polygon(
    std::span<const std::array<double, 2>> points, double radius, std::uint8_t axis,
    double offset, double height, double tol) {
  ExtrudeRoundedPolygonResult out;
  if (!(std::isfinite(tol) && tol > 0.0)) {
    out.error = ExtrudeError::bad_tolerance;
    return out;
  }
  if (axis > 2) {
    out.error = ExtrudeError::bad_axis;
    return out;
  }
  if (!std::isfinite(offset)) {
    out.error = ExtrudeError::bad_offset;
    return out;
  }
  if (!(std::isfinite(height) && height > 0.0)) {
    out.error = ExtrudeError::bad_height;
    return out;
  }

  const std::size_t n = points.size();
  const std::uint32_t count = static_cast<std::uint32_t>(n);

  // Ring coordinates: (u, v), swapped on XZ where the frame with normal +Y runs Z then X.
  std::vector<cad::math::Point2> q(n);
  for (std::size_t i = 0; i < n; ++i) {
    const double u = points[i][0];
    const double v = points[i][1];
    q[i] = (axis == 1) ? cad::math::Point2{v, u} : cad::math::Point2{u, v};
  }

  // Winding in ring coordinates, then the ring's order: the first point stays first and the rest
  // run backwards only when the file list is clockwise, so the ring is always anticlockwise.
  double a2 = 0.0;
  for (std::size_t i = 1; i + 1 < n; ++i) {
    a2 += cad::geom::detail::orient2(q[0], q[i], q[i + 1]);
  }
  const bool forward = a2 > 0.0;
  std::vector<std::uint32_t> idx(n);
  std::vector<cad::math::Point2> p(n);
  for (std::uint32_t k = 0; k < count; ++k) {
    idx[k] = forward ? k : (k == 0 ? 0u : count - k);
    p[k] = q[idx[k]];
  }

  const cad::geom::RingResult rr = cad::geom::rounded_polygon_ring(p, radius);
  if (rr.error != cad::geom::RingError::none) {
    out.error = ExtrudeError::ring;
    out.ring = rr.error;
    return out;
  }

  cad::geom::Plane base;
  if (axis == 0) {
    base = cad::geom::Plane{
        {offset, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
  } else if (axis == 1) {
    base = cad::geom::Plane{
        {0.0, offset, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
  } else {
    base = cad::geom::Plane{
        {0.0, 0.0, offset}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
  }

  RingPrismBuild pb = make_ring_prism(rr.ring, base, height, tol);
  if (pb.error != RingPrismError::none) {
    out.error = ExtrudeError::prism;
    out.prism = pb.error;
    return out;
  }

  // One name per face, in the prism's face order. Ring corner k sits on file point idx[k]: an arc
  // is the corner there, a line is the file edge under it, which is the edge leaving idx[k] when
  // the ring ran forwards and the edge reaching it when the ring ran backwards.
  out.roles.reserve(2 + rr.ring.edges.size());
  out.roles.push_back("end");
  out.roles.push_back("start");
  std::uint32_t corner = 0;
  for (const cad::geom::RingEdge& edge : rr.ring.edges) {
    if (edge.arc) {
      out.roles.push_back("corner[" + std::to_string(idx[corner] + 1u) + "]");
      continue;
    }
    const std::uint32_t e = forward ? idx[corner] : idx[(corner + 1u) % count];
    out.roles.push_back("side[" + std::to_string(e + 1u) + "]");
    ++corner;
  }

  out.body = std::move(pb.body);
  return out;
}

}  // namespace cad::ops
