// asm_place.hpp — instance_transform(): the transform that places one instance of an assembly, built
// from the three `at(...)` coordinates and the `rotate(axis, angle)` of its InstanceRecord (T-325) by
// evaluating those expressions (D-032). A later task applies it to the part's points.
//
// The part is turned about its own origin and then moved to `at`, so `at` is always where the part's
// origin ends up, whatever the rotation:
//
//     instance bracket "right" at(200, 0, 0) rotate(Z, 180deg)
//     -> linear = [-1 0 0; 0 -1 0; 0 0 1] exactly, translation = (200, 0, 0)
//        the part's point (10, 20, 5) lands at (190, -20, 5)
//
// Quarter turns are exact (D-004). Most instances are turned by 90 or 180 degrees, and cos(pi) and
// sin(pi) in floating point give -1 and 1.2e-16, which would tilt every face of a turned part by a
// hair and make its exported coordinates noisy (SPEC: same input, same output, readable diffs). An
// angle within a few rounding errors of a whole number of quarter turns therefore gets the exact
// matrix of 0, 1 and -1. The bound is 8 epsilon on the count of quarter turns, scaled by that count —
// `990deg` in radians divided by pi/2 is not exactly 11 — a pure number about rounding, not a length
// tolerance (AGENTS.md rule 4). An angle such as 90.001deg is far outside it and is used as written.
// Angles of 2^20 quarter turns or more are not snapped: the cast to long long must be safe and nobody
// means them.
//
// The matrix is written entry by entry instead of calling cad::math::rotation, because that computes
// the diagonal as (1 - c) * x * x + c, which is not exactly 1 on the axis for every c.
//
// What is refused: an expression that does not evaluate (eval); a coordinate that is neither a plain
// number nor a length, or is not finite in millimetres (not_length); an angle that is not an angle —
// a plain number is refused, since `rotate(Z, 90)` would be 90 radians, while a length as everywhere
// else is a plain number in the file's unit or carries its own unit (not_angle).
//
// Cost: O(expression nodes × params) — the position's three expressions and the angle each evaluate
// over the node vector against the parameter list. Reads only: safe to call concurrently on shared
// read-only inputs.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/math/mat3.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// Why instance_transform stopped. none on success.
enum class PlaceError : std::uint8_t {
  none,        // 0
  eval,        // 1  evaluate failed (expr = the argument, eval = evaluate's result)
  not_length,  // 2  a coordinate is neither a plain number nor a length, or is not finite in mm
  not_angle,   // 3  the angle is not an angle (a plain number is refused: write 90deg or rad)
};

// The transform of one instance, or why there is none.
struct Placement {
  PlaceError error = PlaceError::none;   // why the transform could not be built
  cad::math::Transform transform{};      // the identity on error
  cad::lang::ExprId expr = 0;            // the argument at fault; 0 when error is none
  EvalResult eval{};                     // evaluate's result for PlaceError::eval; EvalResult{} otherwise
};

namespace detail {

// The cosine and sine of a turn, exact for a whole number of quarter turns: with q = angle /
// 1.5707963267948966 and k = nearbyint(q), an angle with |q| < 1048576 and |q - k| <= 8 * epsilon *
// max(1, |k|) gives c = 1, 0, -1, 0 and s = 0, 1, 0, -1 for k mod 4 = 0, 1, 2, 3 (exact doubles; 0 is
// +0.0); anything else gives std::cos(angle) and std::sin(angle). A NaN angle takes the second branch
// and gives two NaNs.
inline void turn_cos_sin(double angle, double& c, double& s) noexcept {
  const double q = angle / 1.5707963267948966;
  const double k = std::nearbyint(q);
  if (std::fabs(q) < 1048576.0 &&
      std::fabs(q - k) <= 8.0 * std::numeric_limits<double>::epsilon() * std::fmax(1.0, std::fabs(k))) {
    const long long m = ((static_cast<long long>(k) % 4) + 4) % 4;
    switch (m) {
    case 0:
      c = 1.0;
      s = 0.0;
      break;
    case 1:
      c = 0.0;
      s = 1.0;
      break;
    case 2:
      c = -1.0;
      s = 0.0;
      break;
    default:
      c = 0.0;
      s = -1.0;
      break;
    }
    return;
  }
  c = std::cos(angle);
  s = std::sin(angle);
}

// The matrix that turns by an angle whose cosine and sine are c and s, about the axis 0 = X, 1 = Y or
// 2 = Z: the identity with m[i][i] = c, m[i][j] = 0.0 - s, m[j][i] = s, m[j][j] = c for
// i = (axis + 1) % 3 and j = (axis + 2) % 3, so axis 2 gives [c -s 0; s c 0; 0 0 1]. `0.0 - s` and not
// `-s`: with s = +0.0 the entry must be +0.0, not -0.0. Precondition: axis <= 2.
inline cad::math::Mat3 axis_rotation(std::uint8_t axis, double c, double s) noexcept {
  cad::math::Mat3 result = cad::math::Mat3::identity();
  const std::size_t a = axis;
  const std::size_t i = (a + 1) % 3;
  const std::size_t j = (a + 2) % 3;
  result.m[i][i] = c;
  result.m[i][j] = 0.0 - s;
  result.m[j][i] = s;
  result.m[j][j] = c;
  return result;
}

} // namespace detail

// The transform that places one instance: the part turned about its own origin by its `rotate` and
// then moved to its `at`. The arguments of `at` are evaluated and read as lengths — a plain number
// times file_factor, or a value carrying its own unit — and give the translation in mm; the angle is
// evaluated as an angle and read in radians. `nodes` is the expression vector the record's node ids
// index, `params` the parameters its expressions may name, `file_factor` the file's unit in mm.
//
// The checks run in this order: coordinate 0 completely (evaluate, then the length), then coordinate
// 1, then coordinate 2, then the angle (evaluate, then its dimension, then the matrix); the first
// failure stops and gives a default Placement with only error, expr and — for eval — eval set. A
// missing `rotate` leaves the linear part the identity. Returns error none and the transform
// otherwise.
inline Placement instance_transform(const std::vector<cad::lang::Expr>& nodes, const InstanceRecord& r,
                                    std::span<const Param> params, double file_factor) {
  Placement out;
  double coord[3] = {0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < 3; ++i) {
    EvalResult ev = evaluate(nodes, r.at[i], params);
    if (ev.error != EvalError::none) {
      out.error = PlaceError::eval;
      out.expr = r.at[i];
      out.eval = ev;
      return out;
    }
    LengthResult len = as_length(ev.q, file_factor);
    if (len.error != LengthError::none || !std::isfinite(len.mm)) {
      out.error = PlaceError::not_length;
      out.expr = r.at[i];
      return out;
    }
    coord[i] = len.mm;
  }
  if (r.has_rotate) {
    EvalResult ev = evaluate(nodes, r.angle, params);
    if (ev.error != EvalError::none) {
      out.error = PlaceError::eval;
      out.expr = r.angle;
      out.eval = ev;
      return out;
    }
    if (!(ev.q.dim == Dim{0, 1})) {
      out.error = PlaceError::not_angle;
      out.expr = r.angle;
      return out;
    }
    double c = 1.0;
    double s = 0.0;
    detail::turn_cos_sin(ev.q.value, c, s);
    out.transform.linear = detail::axis_rotation(r.axis, c, s);
  }
  out.transform.translation = cad::math::Vec3{coord[0], coord[1], coord[2]};
  return out;
}

} // namespace cad::model
