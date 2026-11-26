// ring_clear.hpp — is every other face of a body clear of the ring of material a rim chamfer
// removes (D-027, T-310)?
//
// Where the ring comes from. A chamfer on a round edge takes away a ring of material around the
// edge's axis: from the smaller to the larger of the rim's old and new radius, and as deep as the
// chamfer is high. add_rim_chamfer checks the two faces it changes; this header asks about the rest
// of the body — a second hole close by, a pocket wall, the edge of the plate.
//
// The ring. Every point whose distance from the line through c along n is between r_lo and r_hi and
// whose height above the plane through c, measured along n, is between -depth and 0. Two examples:
// the mouth of a hole of radius 3 with a 1 mm chamfer is the ring 3 to 4, 1 deep; the outer rim of a
// shoulder of radius 10 on a shaft of radius 6 is the ring 9 to 10, with the shaft inside it.
//
// Two tests per face, and why each is safe. A face is clear along the axis when, with s = 0 at c and
// positive along n, all of its box is below the ring (s_hi < -depth - tol) or all of it is above the
// plane through c (s_lo > tol): a face entirely above that plane is not in the way, and one that
// touches it — a wall rising from the plane — goes on to the second test. A face is clear from the
// axis when all of it is nearer the axis than the ring (rho_max < r_lo - tol) or all of it farther
// (rho_min > r_hi + tol). The ring is round, so that is enough to put it out of the way, and it is
// what lets the ring at a shoulder ignore the shaft through its middle; a box around the ring could
// not, since it would contain the shaft.
//
// What "conservative" means here. A face whose surface is a cylinder on the ring's own axis is judged
// by that cylinder's radius, which is exact: every point of it is at that distance. Every other face
// is judged by its box, which holds the face, so a face is refused whenever the box reaches the ring
// — the answer errs only toward "blocked", a refusal, never a cut into a neighbour. The floor of the
// hole whose mouth is chamfered is the cost: it is a disc whose box holds the axis, and whose corners
// reach past the disc's radius, so it blocks any ring that reaches its depth, even one that starts
// outside the disc.
//
// The axis is one of the six exact coordinate axes because the test reads the box's coordinates
// directly; every setup direction and every turned part's axis is one. There is no rotation, so no
// trigonometry and no tolerance of its own (D-004): tol is the caller's and, in the ring comparisons,
// only widens the ring.
//
// Cost: O(faces + their edges) — one box per face tested, and a box costs that face's edges.
// Thread safety: reads b only; concurrent calls on the same const Body are safe.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>

#include "cad/geom/cylinder.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/axis_clear.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why ring_clear stopped: none when nothing is in the way, bad_axis when n is not one of the six
// exact axis unit vectors, bad_ring when tol, r_lo, r_hi or depth is out of range, blocked when a
// face is in the way.
enum class RingClearError : std::uint8_t {
  none,     // nothing is in the way
  bad_axis, // n is not one of the six exact axis unit vectors
  bad_ring, // tol, r_lo, r_hi or depth out of range
  blocked,  // a face is in the way (face = the first, in face index order)
};

// The answer of ring_clear: the error, and for blocked the face in the way — the first in face index
// order, so the reported face is the same in every build. face is invalid for every other error.
struct RingClear {
  RingClearError error = RingClearError::none;
  cad::topo::FaceId face{};
};

// Whether the ring a rim chamfer removes is clear of every face of b other than the two it changes.
//
// Inputs: b the body, read only; c a point of the ring's axis and n the axis direction, which must be
// one of the six exact coordinate unit vectors; r_lo and r_hi the inner and outer radius of the ring
// and depth how deep it is cut below the plane through c, all lengths in the body's length unit; skip
// the faces not to test — the two faces the chamfer changes; tol the caller's length tolerance.
//
// Returns: bad_axis if n is not an exact axis unit vector; bad_ring if tol or depth is not finite and
// > 0, r_lo is not >= 0, or r_hi is not finite and > r_lo; blocked with the first face in face index
// order that neither test above puts out of the way — a dead face, a face in skip and a face with an
// empty box are not tested; none if no face is in the way.
inline RingClear ring_clear(const cad::topo::Body& b, cad::math::Point3 c, cad::math::Vec3 n,
                            double r_lo, double r_hi, double depth,
                            std::span<const cad::topo::FaceId> skip, double tol) {
  std::uint8_t axis = 0;
  bool positive = false;
  if (!detail::access_axis(n, axis, positive)) {
    return {RingClearError::bad_axis, {}};
  }
  if (!std::isfinite(tol) || !(tol > 0.0) || !(r_lo >= 0.0) || !std::isfinite(r_hi) ||
      !(r_hi > r_lo) || !std::isfinite(depth) || !(depth > 0.0)) {
    return {RingClearError::bad_ring, {}};
  }
  const std::uint8_t ka = static_cast<std::uint8_t>((axis + 1) % 3);
  const std::uint8_t kb = static_cast<std::uint8_t>((axis + 2) % 3);
  auto coord = [](cad::math::Point3 p, std::uint8_t k) noexcept {
    return (k == 0) ? p.x : ((k == 1) ? p.y : p.z);
  };
  const double ck = coord(c, axis);
  const double cka = coord(c, ka);
  const double ckb = coord(c, kb);
  for (std::size_t g = 0; g < b.faces.size(); ++g) {
    const cad::topo::FaceId gid = cad::topo::make_handle<cad::topo::FaceTag>(g);
    const cad::topo::Face& face = b.faces[g];
    if (!face.alive) {
      continue;
    }
    bool in_skip = false;
    for (const cad::topo::FaceId s : skip) {
      if (s == gid) {
        in_skip = true;
        break;
      }
    }
    if (in_skip) {
      continue;
    }
    const cad::math::Box3 box = detail::face_box(b, gid);
    if (cad::math::is_empty(box)) {
      continue;
    }
    const double s_lo = positive ? coord(box.lo, axis) - ck : ck - coord(box.hi, axis);
    const double s_hi = positive ? coord(box.hi, axis) - ck : ck - coord(box.lo, axis);
    if (s_hi < -depth - tol || s_lo > tol) {
      continue;
    }
    double rho_min = 0.0;
    double rho_max = 0.0;
    const cad::topo::SurfaceRef surf = face.surface;
    if (surf.kind == cad::topo::SurfaceKind::cylinder && cad::topo::in_range(b, surf) &&
        frame_on_axis(b.cylinders[surf.index].frame, c, n, tol)) {
      rho_min = b.cylinders[surf.index].radius;
      rho_max = rho_min;
    } else {
      const double a_lo = coord(box.lo, ka) - cka;
      const double a_hi = coord(box.hi, ka) - cka;
      const double b_lo = coord(box.lo, kb) - ckb;
      const double b_hi = coord(box.hi, kb) - ckb;
      const double da = std::max({a_lo, 0.0, -a_hi});
      const double db = std::max({b_lo, 0.0, -b_hi});
      rho_min = std::hypot(da, db);
      rho_max = std::hypot(std::max(std::fabs(a_lo), std::fabs(a_hi)),
                           std::max(std::fabs(b_lo), std::fabs(b_hi)));
    }
    if (rho_max < r_lo - tol || rho_min > r_hi + tol) {
      continue;
    }
    return {RingClearError::blocked, gid};
  }
  return {RingClearError::none, {}};
}

}  // namespace cad::ops
