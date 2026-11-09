// ast.hpp — the data types for parsed expressions, the arguments of statements in .part and .asm
// files (docs/lang/grammar.md, section "Syntax").
//
// A tree is a flat std::vector<Expr> plus the index of its root node: nodes refer to each other by
// ExprId, never by pointer, so a whole tree is a plain value that copies, compares and moves with no
// ownership rules and no allocation graph to walk. The parser of the next task builds one vector per
// expression; a node's children are always earlier entries than the node itself.
//
// Only the fields listed for a node's kind are meaningful; the rest keep the defaults from the
// default constructor, which is what makes Expr copyable without any per-kind bookkeeping.
//
// to_sexpr() is a test and debugging aid, not the canonical formatter for a file. Its format is
// exact and fixed — see the comment above it — because the expression parser's tests compare its
// output string for string. It is not a round-trippable format and nothing parses it.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace cad::lang {

// Index of a node in the vector that holds a tree. Not a pointer: only meaningful together with the
// vector it indexes into.
using ExprId = std::uint32_t;

// What a node is. The set is exactly the expression forms of the grammar.
enum class ExprKind : std::uint8_t {
  Number,  // a number literal: number, text = its unit ("" if none)
  String,  // a string literal: text = its decoded value
  Name,    // an identifier: text = the name
  Member,  // base.name: children = {base}, text = the member name
  Index,   // base[index]: children = {base, index}
  Call,    // callee(args): children = {callee, arg0, arg1, ...}, arg_names = one per argument
  Unary,   // op operand: op is '+' or '-', children = {operand}
  Binary,  // lhs op rhs: op is '+', '-', '*' or '/', children = {lhs, rhs}
  Tuple,   // (e0, e1, ...): children = the elements, at least 2
};

// One node. Only the fields listed for its kind above are meaningful; the others keep their defaults.
struct Expr {
  ExprKind kind = ExprKind::Number;
  std::uint32_t line = 1;     // 1-based line of the node's first token
  std::uint32_t column = 1;   // 1-based byte column of the node's first token
  double number = 0.0;
  std::string text;
  char op = 0;
  std::vector<ExprId> children;
  std::vector<std::string> arg_names;  // Call only: "" for a positional argument
};

// Prints the tree rooted at `root` (an index into `nodes`) as one line in a fixed S-expression
// format, for tests and debugging. Children are printed recursively, separated by exactly one
// space:
//   Number: the std::to_chars(value) shortest round-trip form, then text with no separator, so
//     8 -> "8", 0.5 with unit mm -> "0.5mm", 1e-3 -> "0.001", -0.0 -> "-0".
//   String: text quoted, with " written \", \ written \\, a newline byte written \n and a tab byte
//     written \t; every other byte unchanged.
//   Name: text.
//   Member: "(. <base> <text>)".
//   Index: "([] <base> <index>)".
//   Call: "(call <callee>" then one space and either "<arg>" or "<name>:<arg>" per argument, then
//     ")". With no arguments: "(call <callee>)".
//   Unary: "(<op> <operand>)".
//   Binary: "(<op> <lhs> <rhs>)".
//   Tuple: "(tuple <e0> <e1> ...)".
// The caller guarantees `nodes` is well formed: `root` and every child id are in range, each node
// has the children its kind lists, and there are no cycles. to_sexpr checks none of this. The
// output depends only on the tree, so it is identical in every build and on every thread count.
std::string to_sexpr(const std::vector<Expr>& nodes, ExprId root);

}  // namespace cad::lang
