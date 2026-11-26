// expr_format.hpp — format_expr(): an expression tree as canonical source text, the expression half
// of `cad fmt` (SPEC §2, §7). Canonical means one spelling per meaning — `8.0`, `8` and `8.000` all
// print as `8`, spacing is fixed — so two files that mean the same thing format to the same text and
// a version-control diff shows only real changes.
//
// Round trip: for any expression parse_expression accepts, formatting it and parsing the result gives
// the same tree, and formatting again gives the same text.
//
// Number: the value, then its unit with nothing between. The value is written in fixed notation when
// it is 0 or its magnitude is in [1e-6, 1e15) and in scientific notation otherwise, in both cases the
// shortest text that reads back to the same double: `8`, `0.0001`, `100000`, but `1e-07`, `1e+15`,
// `1.5e+300`. Why: fixed notation is what people write for the sizes in a part file (a 0.0001 mm
// tolerance should not become `1e-04`); scientific is used only for values no part file needs in
// fixed form.
//
// Parentheses appear only where they change the meaning, and there are no other spaces and no
// newlines. A Binary node wraps its left operand when that operand's precedence is lower than its
// own, and its right operand when that precedence is lower than or equal to its own; the precedence
// of `&` is 0, of `+` and `-` 1, of `*` and `/` 2, of every node that is not Binary 3. The operators
// are left-associative, so `a - (b - c)` keeps its parentheses and `(a - b) - c` prints as
// `a - b - c`.
// A Unary node wraps its operand when the operand is a Binary or a Unary node.
#pragma once

#include <span>
#include <string>

#include "cad/lang/ast.hpp"

namespace cad::lang {

// Canonical source text of the expression rooted at nodes[root], on one line.
// In: nodes, storage as produced by parse_expression (it may hold other trees too; only the subtree
// reachable from root is read) and root, an index into it. The caller guarantees the subtree is well
// formed: every child id is in range, each node has the children its kind lists, no cycles.
// Out: the text, following the number, string, spacing and parenthesis rules at the top of this file.
// Depends only on the tree, so it is identical in every build and on every thread count.
// May throw std::bad_alloc; nothing else.
std::string format_expr(std::span<const Expr> nodes, ExprId root);

}  // namespace cad::lang
