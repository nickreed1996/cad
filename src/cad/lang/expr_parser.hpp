// expr_parser.hpp — parse_expression(): one expression (one argument of a statement, such as `8`,
// `+Z`, `cable_slot.floor` or `rect(center: (50, 30), size: (40, 12))`) taken from the tokens of
// tokenize() and built into the tree of "cad/lang/ast.hpp".
//
// The grammar is docs/lang/grammar.md, section "Syntax (EBNF)", rules `expression` to `call_arg`,
// implemented as recursive descent with one function per rule. Operators are left-associative and a
// unary sign takes at most one `+` or `-`. A call is never followed by more path steps inside the
// same primary, so `f(1).x` parses `f(1)` and stops at the `.`.
//
// Two operator levels: `expression = sum { "&" sum } ;` and `sum = term { ("+" | "-") term } ;`.
// `&` names an edge by the two faces that separate it (SPEC §3.1, D-027) and binds most loosely, so
// `a + b & c` is the `&` of `a + b` and `c`.
//
// Where an expression ends: parsing stops at the first token that cannot continue it and pos is left
// on that token, because a statement's arguments are juxtaposed and the statement parser (a later
// task) reads what follows.
//
// Newlines and comments: the open `(` and `[` tokens are counted (call arguments, parentheses or
// tuples, lists and indexes all count). While at least one is open, Newline and Comment tokens are
// skipped wherever the parser looks at the next token, so a long argument list can wrap. With none
// open they are not skipped and end the expression like any other token: `x\n+1` parses `x`.
//
// Size: one call appends at most 4096 nodes; contents the caller already put in the vector do not
// count. Appending one more is the error "expression too long", reported at the token the parser is
// looking at, and nothing is appended. An operator chain or a member chain is parsed in a loop and
// needs no brackets, so the limit on open brackets does not bound it, and such a chain builds a tree
// as deep as it is long; bounding the tree is what keeps every recursive consumer of it (to_sexpr,
// format_expr, the evaluator) within its stack.
//
// Nodes: appended to the caller's vector in post-order — every node after all of its children, so
// the root is the last node appended and every child id is smaller than its parent's. Contents the
// caller already put in the vector are never removed or changed. Positions: Number, String and Name
// take theirs from their token; Member, Index and Call from their base or callee node; Unary from the
// sign token; Binary from its left operand; Tuple from its `(` token; List from its `[` token.
//
// Error policy: on failure exactly one Diagnostic is appended — the first problem found, at the
// offending token — and nothing throws, for any input. On success no diagnostic is appended.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"

namespace cad::lang {

// A problem found while parsing: where (the offending token's line and column) and what.
struct Diagnostic {
  std::uint32_t line = 1;
  std::uint32_t column = 1;
  std::string message;
};

// Parses one expression starting at tokens[pos].
// In: tokens, the output of tokenize() (it ends with an End token); pos < tokens.size().
// Out: on success returns the root id, nodes holds the new nodes appended after the ones already
// there, pos is the index of the first token after the expression, and diagnostics is unchanged. On
// failure returns std::nullopt and appends exactly one Diagnostic; pos and any nodes appended are
// then unspecified. Existing contents of nodes and diagnostics are never removed or changed.
// Never throws for bad input.
std::optional<ExprId> parse_expression(std::span<const Token> tokens, std::size_t& pos,
                                       std::vector<Expr>& nodes,
                                       std::vector<Diagnostic>& diagnostics);

}  // namespace cad::lang
