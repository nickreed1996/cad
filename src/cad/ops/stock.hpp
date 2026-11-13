// stock.hpp — make_stock and stock_face_role: the solid block a part is machined from, the first body
// of its build, and the role of each of the block's six faces (T-121).
//
// What this is for. SPEC §0's `process mill_3axis { stock block(100, 60, 20) }` names the solid the
// part is cut from, and the MVP (SPEC §5) needs only the rectangular block. make_stock builds it from
// the size read_process (T-119) returns; every op then cuts into the body it returns.
//
// Where the block sits. x in [0, X], y in [0, Y], z in [0, Z] for size (X, Y, Z). It is at the origin
// because the SPEC §0 hand trace measures the part's features from there.
//
// Why make_prism, and why this base. The block is make_prism over the base rectangle
// (0, 0, 0), (X, 0, 0), (X, Y, 0), (0, Y, 0) with height (0, 0, Z). That gives the planes, the lines
// and a fixed entity order for free (D-004, D-009): one plane per face and one line per edge, in
// make_prism's order. The base runs anticlockwise seen from +Z, so the height points to the outside of
// the base and make_prism's outward normals are the block's outward normals.
//
// Which face is which, in make_prism's fixed order: face 0 the top at z = Z, face 1 the bottom at
// z = 0, and face 2 + k the side over base edge k -> k + 1 — face 2 at y = 0, face 3 at x = X,
// face 4 at y = Y, face 5 at x = 0.
//
// The role table: face 0 "top", 1 "bottom", 2 "side[-Y]", 3 "side[+X]", 4 "side[+Y]", 5 "side[-X]".
// SPEC §3.1 names a stock face `stock.<role>` (stock.bottom) and SPEC §3.1.1 requires every generated
// face a documented role; the naming module (later) builds the full names from these strings. A side's
// qualifier is the direction the face's outward normal points: a name that says where the face looks
// reads the same whatever the stock's size.
//
// Why the size and tolerance checks come before make_prism. One clear error per bad input (D-004):
// make_prism's own reasons are geometric, so an input make_stock can name here must not reach it.
// too_thin keeps every edge of the block longer than the tolerance make_prism checks — an edge of the
// block is one of X, Y or Z, and each is more than 2 * tol by the time step 4 runs.
//
// Cost: O(1) — one make_prism over a base of four points. Thread safety: both functions are pure;
// nothing shared, no global state. make_stock is not noexcept: the body's vectors may allocate.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <string_view>, <vector>, cad/math/point3.hpp,
// cad/math/vec3.hpp, cad/ops/prism.hpp and cad/topo/body.hpp.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why make_stock refused its input, and what it checked first. The checks run in the order of the
// enumerators (see make_stock), so for an input that breaks several rules the caller always gets the
// same, single reason.
enum class StockError : std::uint8_t {
  none,           // success
  bad_size,       // a size is not finite and > 0 (axis = its index 0, 1, 2)
  bad_tolerance,  // !(std::isfinite(tol) && tol > 0.0)
  too_thin,       // a size is not > 2 * tol (axis = its index): a face or edge would be below
                  // tolerance
  prism,          // make_prism failed (prism = its error); not expected after the checks above
};

// On success error == none and body is the block. Otherwise body is empty, axis says which size for
// bad_size and too_thin (0 otherwise) and prism is make_prism's error for error == prism.
struct StockBuild {
  StockError error = StockError::none;
  cad::topo::Body body;
  std::uint8_t axis = 0;
  PrismError prism = PrismError::none;
};

// The block x in [0, size[0]], y in [0, size[1]], z in [0, size[2]] (millimetres), with tolerance tol.
//
// Inputs: size, the three side lengths in millimetres, and tol > 0, the body's linear tolerance, given
// straight to make_prism as the body's tol. Steps, the first failure ending the call:
//   1. for i = 0, 1, 2 in order: bad_size with axis i unless std::isfinite(size[i]) && size[i] > 0.0;
//   2. bad_tolerance unless std::isfinite(tol) && tol > 0.0;
//   3. for i = 0, 1, 2 in order: too_thin with axis i unless size[i] > 2.0 * tol;
//   4. make_prism over the base rectangle with height (0, 0, size[2]) and tol — error == prism with
//      its error when that fails, otherwise the block.
// On success body is make_prism's: its faces, edges, vertices, planes and lines in make_prism's order
// (D-004). Every test is written with ! around the comparison it wants to pass, so a NaN or an
// infinite size gives bad_size and a NaN, an infinite or a tol <= 0 gives bad_tolerance.
//
// Cost: O(1). Thread safety: pure. Not noexcept: the body's vectors may allocate.
inline StockBuild make_stock(const std::array<double, 3>& size, double tol) {
  // 1. Every size finite and positive, the lowest index first.
  for (std::size_t i = 0; i < 3; ++i) {
    if (!(std::isfinite(size[i]) && size[i] > 0.0))
      return StockBuild{StockError::bad_size, cad::topo::Body{}, static_cast<std::uint8_t>(i),
                        PrismError::none};
  }

  // 2. The tolerance make_prism is about to be given.
  if (!(std::isfinite(tol) && tol > 0.0))
    return StockBuild{StockError::bad_tolerance, cad::topo::Body{}, 0, PrismError::none};

  // 3. No size may be at or below twice the tolerance.
  for (std::size_t i = 0; i < 3; ++i) {
    if (!(size[i] > 2.0 * tol))
      return StockBuild{StockError::too_thin, cad::topo::Body{}, static_cast<std::uint8_t>(i),
                        PrismError::none};
  }

  // 4. The base rectangle, anticlockwise seen from +Z, swept by the height (0, 0, Z). The points are
  // built from 0.0 and the sizes directly.
  const std::vector<cad::math::Point3> base = {
      cad::math::Point3{0.0, 0.0, 0.0},
      cad::math::Point3{size[0], 0.0, 0.0},
      cad::math::Point3{size[0], size[1], 0.0},
      cad::math::Point3{0.0, size[1], 0.0},
  };
  const PrismBuild p = make_prism(base, cad::math::Vec3{0.0, 0.0, size[2]}, tol);
  if (p.error != PrismError::none)
    return StockBuild{StockError::prism, cad::topo::Body{}, 0, p.error};
  return StockBuild{StockError::none, p.body, 0, PrismError::none};
}

// The role of face f of a body from make_stock: 0 "top", 1 "bottom", 2 "side[-Y]", 3 "side[+X]",
// 4 "side[+Y]", 5 "side[-X]"; any other f gives "" (not a face of the stock). The role strings are the
// <role> part of the SPEC §3.1 name `stock.<role>`; the naming module (later) builds the full name.
// Cost: O(1). Thread safety: pure. noexcept.
inline std::string_view stock_face_role(std::uint32_t f) noexcept {
  switch (f) {
    case 0:
      return "top";
    case 1:
      return "bottom";
    case 2:
      return "side[-Y]";
    case 3:
      return "side[+X]";
    case 4:
      return "side[+Y]";
    case 5:
      return "side[-X]";
    default:
      return "";
  }
}

}  // namespace cad::ops
