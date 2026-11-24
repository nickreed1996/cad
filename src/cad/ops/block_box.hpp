// block_box.hpp — decides whether a body is an axis-aligned block and, if it is, reports how big
// it is and which face is on which side.
//
// For `op contour` (D-019), which cuts around the outside of a block (the stock, or the stock
// after face mills). The runner of that op needs all three answers — that the body IS a block,
// its size, and which face is on which side (the two faces across the cut keep their names) — and
// each of the three needs the box, so they are answered together in one pass over the body.
//
// Example, a 100 x 60 x 20 stock sitting on the origin:
//     block_box(stock, 1e-6)
//     // box (0,0,0) .. (100,60,20); face = {5, 3, 2, 4, 1, 0}  (-X, +X, -Y, +Y, -Z, +Z)
//
// "Block" here means: exactly 8 live vertices, every one of them within tol of a different corner
// of their own bounding box; exactly 6 live planar faces whose planes have exact axis normals, one
// per side of that box, each within tol of that side's level. Dead entities (alive == false) are
// skipped everywhere, as if they were not there.
//
// The normals are compared exactly and the positions with a tolerance: every block the kernel
// builds has exact axis normals, and a body that is only nearly a block is not one. The extent
// test rejects a coordinate whose box is thinner than 2 tol, because below that a coordinate could
// be within tol of both ends and the corner codes of step 4 would not say which end it is at. A
// face counts by its OUTWARD normal — the plane normal negated when face.reversed — so a reversed
// face is on the side its outward normal points to, like any other face.
//
// Cost: O(V + F), one pass over the vertices and one over the faces. Reads the body only, so it is
// safe to call concurrently on different bodies and on a shared body with no lock.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "cad/geom/plane.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why block_box gave no box.
enum class BlockBoxError : std::uint8_t {
  none,          // the body is a block; box and face are set
  bad_tolerance, // tol is not finite and > 0
  not_block,     // the body is not an axis-aligned block
};

// The answer of block_box. On success error == none, box is the box of the live vertices and
// face[s] is the index (into b.faces) of the face on side s:
// 0 -X, 1 +X, 2 -Y, 3 +Y, 4 -Z, 5 +Z.
// On failure box is the default (empty) Box3 and face is all zeros.
struct BlockBox {
  BlockBoxError error = BlockBoxError::none;
  cad::math::Box3 box;
  std::array<std::uint32_t, 6> face{};
};

// Tells whether the body b is an axis-aligned block within tol (model units, finite and > 0).
//
// Checks in this order (D-004); every failure after the first is not_block, and dead entities are
// skipped everywhere: (1) tol finite and > 0, else bad_tolerance; (2) exactly 8 live vertices, and
// their bounding box per coordinate with < and >; (3) every extent hi - lo > 2 * tol; (4) each
// live vertex within tol of one end or the other of every coordinate, with all 8 corner codes
// distinct; (5) exactly 6 live faces, each a plane with an exact ± axis normal, at that side's
// level within tol, one face per side.
//
// Returns a BlockBox: on success the box of the live vertices and the six face indices by side; on
// failure an empty box and no faces. The normal test is exact (see the file header); the position
// tests use tol. Reads b only.
inline BlockBox block_box(const cad::topo::Body& b, double tol) {
  auto fail = [](BlockBoxError e) {
    BlockBox f;
    f.error = e;
    return f;
  };

  // 1
  if (!(std::isfinite(tol) && tol > 0.0))
    return fail(BlockBoxError::bad_tolerance);

  // 2: the box of the live vertices
  std::size_t nv = 0;
  for (const auto& v : b.vertices) {
    if (v.alive)
      ++nv;
  }
  if (nv != 8)
    return fail(BlockBoxError::not_block);

  std::array<double, 3> lo{HUGE_VAL, HUGE_VAL, HUGE_VAL};
  std::array<double, 3> hi{-HUGE_VAL, -HUGE_VAL, -HUGE_VAL};
  for (const auto& v : b.vertices) {
    if (!v.alive)
      continue;
    const std::array<double, 3> p{v.point.x, v.point.y, v.point.z};
    for (std::size_t k = 0; k < 3; ++k) {
      if (p[k] < lo[k])
        lo[k] = p[k];
      if (p[k] > hi[k])
        hi[k] = p[k];
    }
  }

  // 3: no coordinate thinner than 2 tol
  for (std::size_t k = 0; k < 3; ++k) {
    if (!(hi[k] - lo[k] > 2.0 * tol))
      return fail(BlockBoxError::not_block);
  }

  // 4: one vertex per corner; a vertex not at either end of a coordinate is not in a corner
  std::array<bool, 8> corner{};
  for (const auto& v : b.vertices) {
    if (!v.alive)
      continue;
    const std::array<double, 3> p{v.point.x, v.point.y, v.point.z};
    unsigned code = 0;
    for (std::size_t k = 0; k < 3; ++k) {
      if (std::fabs(p[k] - hi[k]) <= tol) {
        code |= (1u << k);
      } else if (!(std::fabs(p[k] - lo[k]) <= tol)) {
        return fail(BlockBoxError::not_block);
      }
    }
    if (corner[code])
      return fail(BlockBoxError::not_block);
    corner[code] = true;
  }

  // 5: one face per side
  std::size_t nf = 0;
  for (const auto& f : b.faces) {
    if (f.alive)
      ++nf;
  }
  if (nf != 6)
    return fail(BlockBoxError::not_block);

  // "c is exactly v", written so that -Wfloat-equal stays an error.
  const auto exact = [](double c, double v) { return !(c < v || c > v); };

  BlockBox out;
  std::array<bool, 6> taken{};
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    const cad::topo::Face& f = b.faces[i];
    if (!f.alive)
      continue;
    if (f.surface.kind != cad::topo::SurfaceKind::plane)
      return fail(BlockBoxError::not_block);
    if (!(f.surface.index < b.planes.size()))
      return fail(BlockBoxError::not_block);
    const cad::geom::Plane& pl = b.planes[f.surface.index];
    const std::array<double, 3> o{pl.origin.x, pl.origin.y, pl.origin.z};
    const std::array<double, 3> n{pl.normal.x, pl.normal.y, pl.normal.z};
    std::size_t axis = 3;
    for (std::size_t k = 0; k < 3; ++k) {
      if (!exact(n[(k + 1) % 3], 0.0) || !exact(n[(k + 2) % 3], 0.0))
        continue;
      if (exact(n[k], 1.0) || exact(n[k], -1.0)) {
        axis = k;
        break;
      }
    }
    if (axis == 3)
      return fail(BlockBoxError::not_block);
    const bool positive = exact(n[axis], 1.0) != f.reversed;
    const std::size_t s = 2 * axis + (positive ? 1u : 0u);
    const double level = positive ? hi[axis] : lo[axis];
    if (!(std::fabs(o[axis] - level) <= tol))
      return fail(BlockBoxError::not_block);
    if (taken[s])
      return fail(BlockBoxError::not_block);
    taken[s] = true;
    out.face[s] = static_cast<std::uint32_t>(i);
  }

  // 6
  out.box.lo.x = lo[0];
  out.box.lo.y = lo[1];
  out.box.lo.z = lo[2];
  out.box.hi.x = hi[0];
  out.box.hi.y = hi[1];
  out.box.hi.z = hi[2];
  return out;
}

}  // namespace cad::ops
