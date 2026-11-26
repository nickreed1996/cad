// eval.hpp — evaluate(): the value of a parsed expression (cad/lang/ast.hpp) as a quantity, a number
// with a dimension. First file of the model module (docs/architecture.md, rank 6: the syntax tree of a
// part file becomes the operation graph of a build, which the build then runs); the later tasks of the
// module resolve statements and named parameters and hand geometry to ops, and each of them needs the
// arguments of a statement turned into a checked number first.
//
// What a quantity is: a double together with a Dim, the exponents of length and of angle. Tracking
// them makes `depth 30deg` and `10mm + 30deg` an error the user sees, with the node that caused it,
// instead of a number that is quietly wrong by the ratio of a degree to a radian. Only length and
// angle appear: the language has no mass, time or temperature, so no other dimension is tracked.
//
// The kernel units are millimetres for length and radians for angle, and every unit is converted here,
// at the boundary between the text of a file and the kernel (SPEC §2.4): nothing downstream has to
// know what unit the author wrote, and one value means one thing everywhere below this file. A plain
// number stays plain — dim {0, 0} and no multiplication — because at this point nothing says whether
// `width 8` is a length or a count; the caller that expects a length decides what it means, and the
// file's `units` statement is its business, not this function's.
//
// The unit table is in unit_factor: mm, cm, m, um, in, ft for length, rad and deg for angle. Each
// factor is an exact decimal literal (25.4, 304.8, 0.017453292519943295) applied by one
// multiplication, never a chain of conversions or a division: the same text gives the same bits in
// every build and on every thread count (docs/decisions/D-004), because one correctly rounded
// multiply of the same two doubles always does. `deg` is pi / 180 written as that literal, so it too
// costs one multiplication and no call to a transcendental function, whose rounding is not fixed.
//
// The rules, one per node kind, are written next to evaluate; they fix the order the children are
// visited (depth first, left to right) and the order the checks at one node are made, so which error
// is returned is as fixed as its value. The first error wins and carries the id of the node where it
// was found: a caller with the token positions in hand can turn that node into a diagnostic pointing
// at a line and column of the file, which is why errors return a node rather than only a reason.
// A node's value is checked for finiteness as soon as it is computed, so an overflow is reported at
// the operator that overflowed, not at the root above it.
//
// Why exponents are limited to -8 .. 8: an expression is a dimension for a check and nothing else
// downstream raises a power that high, so an unbounded exponent — `1mm * 1mm * ... * 1mm` repeated —
// would say nothing useful and could wrap the int8_t exponents. The limit is checked before the value
// is computed, and the sum is taken in int so neither term can overflow on the way.
//
// Why the unsupported kinds are refused rather than ignored: a call, a member, an index, a tuple, a
// list or a string has no value as a quantity, and skipping it silently would evaluate `f(1) + 2mm` to
// 2mm and build the wrong part. Refusing it names the node the language needs an extension for.
//
// Precondition: `nodes` is well formed in the way to_sexpr requires — `root` and every child id in
// range, each node holding the children its kind lists, no cycles — and a Unary node's op is '+' or
// '-' and a Binary node's one of '+', '-', '*', '/' or '&', as the expression parser guarantees.
// None of this is checked here. Recursion depth is the depth of the tree.
//
// Cost: O(nodes in the tree * params.size()) for the name lookups; O(1) per node when there are no
// parameters. Thread safety: pure — it reads its arguments and allocates nothing, so it is safe to
// call concurrently on shared read-only trees.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"

namespace cad::model {

// The dimension of a quantity: the exponents of length and of angle. {0, 0} is a plain number,
// {1, 0} a length, {2, 0} an area, {0, 1} an angle, {-1, 0} per length.
struct Dim {
  std::int8_t length = 0;
  std::int8_t angle = 0;
};

// True when both exponents are equal. Exact integer comparison: two dimensions are never equal within
// a tolerance, only the same or different.
constexpr bool operator==(Dim a, Dim b) noexcept { return a.length == b.length && a.angle == b.angle; }

// A value in the kernel's units: millimetres for length, radians for angle (their powers for other
// exponents), with its dimension.
struct Quantity {
  double value = 0.0;
  Dim dim{};
};

// A named parameter visible to an expression.
struct Param {
  std::string name;
  Quantity q;
};

// Why evaluate failed. none on success.
enum class EvalError : std::uint8_t {
  none,
  unknown_unit,      // a Number's unit is not in the unit table
  unknown_name,      // a Name matches no Param
  unsupported,       // a String, Member, Index, Call, Tuple or List node
  dim_mismatch,      // + or - between different dimensions
  division_by_zero,  // / with a right operand whose value is zero (+0.0 or -0.0)
  exponent_range,    // * or / would give an exponent outside -8 .. 8
  not_finite,        // a result value is infinite or NaN
};

// The result: on success error == none, q the value and at == root; otherwise q is Quantity{} and
// at is the node where the first error was found.
struct EvalResult {
  Quantity q{};
  EvalError error = EvalError::none;
  cad::lang::ExprId at = 0;
};

// The unit table: the factor converts a value in that unit to the kernel unit by one multiplication
// (value * factor), and dim is the unit's dimension.
//   mm 1.0 {1,0}; cm 10.0 {1,0}; m 1000.0 {1,0}; um 0.001 {1,0}; in 25.4 {1,0}; ft 304.8 {1,0};
//   rad 1.0 {0,1}; deg 0.017453292519943295 {0,1} (pi / 180, correctly rounded, written as this literal).
// A Number with text "" is a plain number: {number, {0, 0}}, no multiplication.
// Returns false for any other unit text, and leaves factor and dim unchanged.
constexpr bool unit_factor(std::string_view unit, double& factor, Dim& dim) noexcept {
  if (unit == "mm") {
    factor = 1.0;
    dim = Dim{1, 0};
  } else if (unit == "cm") {
    factor = 10.0;
    dim = Dim{1, 0};
  } else if (unit == "m") {
    factor = 1000.0;
    dim = Dim{1, 0};
  } else if (unit == "um") {
    factor = 0.001;
    dim = Dim{1, 0};
  } else if (unit == "in") {
    factor = 25.4;
    dim = Dim{1, 0};
  } else if (unit == "ft") {
    factor = 304.8;
    dim = Dim{1, 0};
  } else if (unit == "rad") {
    factor = 1.0;
    dim = Dim{0, 1};
  } else if (unit == "deg") {
    factor = 0.017453292519943295;
    dim = Dim{0, 1};
  } else {
    return false;
  }
  return true;
}

namespace detail {

// The largest absolute value of a dimension exponent an expression may hold.
constexpr int kMaxExponent = 8;

// The failure result of the node `id`: an empty quantity, the error, the node.
inline EvalResult failed(EvalError e, cad::lang::ExprId id) noexcept {
  return EvalResult{Quantity{}, e, id};
}

// The dimension of `a` times `c` (divide false) or `a` divided by `c` (divide true): the exponents
// added or subtracted in int, so neither sum wraps on the way. Returns false, leaving `out`
// unchanged, when an exponent lands outside -kMaxExponent .. kMaxExponent.
inline bool combine_dim(Dim a, Dim c, bool divide, Dim& out) noexcept {
  const int length = static_cast<int>(a.length) + (divide ? -static_cast<int>(c.length) : static_cast<int>(c.length));
  const int angle = static_cast<int>(a.angle) + (divide ? -static_cast<int>(c.angle) : static_cast<int>(c.angle));
  if (length < -kMaxExponent || length > kMaxExponent || angle < -kMaxExponent || angle > kMaxExponent) {
    return false;
  }
  out = Dim{static_cast<std::int8_t>(length), static_cast<std::int8_t>(angle)};
  return true;
}

// The value of the tree rooted at `id`, in the same rules and the same error order as evaluate; see
// it. Recursion depth is the depth of that subtree.
inline EvalResult eval_at(const std::vector<cad::lang::Expr>& nodes, cad::lang::ExprId id,
                          std::span<const Param> params) {
  using cad::lang::ExprKind;
  const cad::lang::Expr& node = nodes[id];
  switch (node.kind) {
  case ExprKind::Number: {
    double value = node.number;
    Dim dim{};
    if (!node.text.empty()) {
      double factor = 0.0;
      if (!unit_factor(node.text, factor, dim)) return failed(EvalError::unknown_unit, id);
      value = node.number * factor;
    }
    if (!std::isfinite(value)) return failed(EvalError::not_finite, id);
    return EvalResult{Quantity{value, dim}, EvalError::none, id};
  }
  case ExprKind::Name: {
    for (const Param& p : params) {
      if (p.name == node.text) return EvalResult{p.q, EvalError::none, id};
    }
    return failed(EvalError::unknown_name, id);
  }
  case ExprKind::Unary: {
    const EvalResult a = eval_at(nodes, node.children[0], params);
    if (a.error != EvalError::none) return a;
    const double value = (node.op == '-') ? -a.q.value : a.q.value;
    if (!std::isfinite(value)) return failed(EvalError::not_finite, id);
    return EvalResult{Quantity{value, a.q.dim}, EvalError::none, id};
  }
  case ExprKind::Binary: {
    if (node.op == '&') return failed(EvalError::unsupported, id);
    const EvalResult a = eval_at(nodes, node.children[0], params);
    if (a.error != EvalError::none) return a;
    const EvalResult c = eval_at(nodes, node.children[1], params);
    if (c.error != EvalError::none) return c;
    if (node.op == '+' || node.op == '-') {
      if (!(a.q.dim == c.q.dim)) return failed(EvalError::dim_mismatch, id);
      const double value = (node.op == '+') ? a.q.value + c.q.value : a.q.value - c.q.value;
      if (!std::isfinite(value)) return failed(EvalError::not_finite, id);
      return EvalResult{Quantity{value, a.q.dim}, EvalError::none, id};
    }
    const bool divide = (node.op == '/');
    if (divide && std::fpclassify(c.q.value) == FP_ZERO) return failed(EvalError::division_by_zero, id);
    Dim dim{};
    if (!combine_dim(a.q.dim, c.q.dim, divide, dim)) return failed(EvalError::exponent_range, id);
    const double value = divide ? a.q.value / c.q.value : a.q.value * c.q.value;
    if (!std::isfinite(value)) return failed(EvalError::not_finite, id);
    return EvalResult{Quantity{value, dim}, EvalError::none, id};
  }
  case ExprKind::String:
  case ExprKind::Member:
  case ExprKind::Index:
  case ExprKind::Call:
  case ExprKind::Tuple:
  case ExprKind::List:
    return failed(EvalError::unsupported, id);
  }
  return failed(EvalError::unsupported, id);
}

}  // namespace detail

// The value of the tree rooted at `root` in `nodes`, with names looked up in `params`.
// Rules, by node kind (children evaluated depth first, left to right; the first error stops the
// evaluation and is returned with the node where it was found):
//   Number: text "" -> {number, {0,0}}; a unit in the table -> {number * factor, dim}; otherwise
//           unknown_unit at this node.
//   Name:   the q of the first Param in params (in order) whose name == text; none: unknown_name at
//           this node.
//   Unary:  evaluate the operand; '+' gives it unchanged, '-' gives {-value, dim}.
//   Binary: '&': unsupported at this node, without evaluating either child (an edge reference names
//           two faces, not a quantity; SPEC §3.1, D-027).
//           Otherwise evaluate lhs, then rhs (a = lhs, c = rhs); then by op:
//           '+', '-': a.dim == c.dim, else dim_mismatch at this node; {a.value + c.value, a.dim} or
//                     {a.value - c.value, a.dim}.
//           '*':      dim = {a.length + c.length, a.angle + c.angle}, value a.value * c.value.
//           '/':      c.value is zero (std::fpclassify == FP_ZERO): division_by_zero at this node;
//                     dim = {a.length - c.length, a.angle - c.angle}, value a.value / c.value.
//           For '*' and '/', an exponent outside -8 .. 8 is exponent_range at this node (checked
//           before the value is computed; compute the exponents in int, not int8_t).
//   String, Member, Index, Call, Tuple, List: unsupported at this node, without evaluating its children.
// After computing a node's value (Number, Unary, Binary): if !std::isfinite(value), not_finite at
// this node. (A Name's value is taken as given.)
// Errors found at the same node are reported in the order the rules above list them.
// A plain number stays plain: the file's `units` statement does not apply here; the caller that knows
// a length is expected decides what a plain number means.
// Precondition: nodes is well formed (as to_sexpr requires: root and children in range, each node has
// the children its kind lists, no cycles). Recursion depth is the tree's depth.
// Cost: O(nodes in the tree * params.size()) for the name lookups. Reads its inputs only.
inline EvalResult evaluate(const std::vector<cad::lang::Expr>& nodes, cad::lang::ExprId root,
                           std::span<const Param> params) {
  return detail::eval_at(nodes, root, params);
}

}  // namespace cad::model
