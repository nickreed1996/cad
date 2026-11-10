// parser.hpp — parse_file(): a whole .part or .asm file, given as the tokens of tokenize(), turned
// into a tree of statements.
//
// The grammar is docs/lang/grammar.md, section "Syntax (EBNF)", rules `file`, `statement`, `block`,
// `sep` and `argument`, implemented as recursive descent. The expression rules (everything from
// `expression` to `call_arg`, which is what an `argument` is) are not repeated here: every argument
// is parsed by parse_expression of "cad/lang/expr_parser.hpp", which appends its nodes after the
// nodes already in the one vector the whole file shares, so an entry of Statement::args indexes
// SyntaxTree::exprs for the rest of the file.
//
// Statement order: a statement is appended to SyntaxTree::statements when its keyword is read,
// before its arguments and block are parsed (pre-order). SyntaxTree::root is therefore statement 0,
// the one top-level statement, and a parent's StmtId is smaller than each of its children's; its
// body is filled while its block is parsed.
//
// Comments: SyntaxTree::comments holds every Comment token of the whole stream in source order —
// this includes comments inside brackets, which parse_expression skips but the formatter must keep.
// After that copy, the statement level ignores Comment tokens: wherever this parser looks at the
// next token it first steps over them. A comment always ends at a newline or the end of input, so
// ignoring one never joins two lines.
//
// Separators: Newline and ";" are the separators (grammar rule `sep`). They are skipped where the
// grammar has { sep } — before the top-level statement, around statements inside a block — and
// otherwise they end a statement: a statement's arguments stop at the first `{`, `}`, separator or
// end of input; after the top-level statement a separator or the end of input is required, and
// after a statement inside a block a separator or `}`.
//
// Error policy (AGENTS.md: expected failures are values, not exceptions): parse_file stops at the
// first error, returns false and appends exactly one Diagnostic, and nothing throws for bad input.
// Where this parser itself (not parse_expression) inspects a token and finds an Error token, the
// diagnostic is that token's own message at that token.
//
// Nesting: at most 64 blocks may be open at once; opening a 65th is an error at its `{`. Since every
// nested statement is behind an open block, this bounds the parser's recursion.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"

namespace cad::lang {

// Index of a statement in SyntaxTree::statements.
using StmtId = std::uint32_t;

// One statement: keyword, arguments, optional block.
struct Statement {
  std::string keyword;       // the leading identifier
  std::uint32_t line = 1;    // position of the keyword token
  std::uint32_t column = 1;
  std::vector<ExprId> args;  // root of each argument, in order, into SyntaxTree::exprs
  bool has_block = false;    // true if a { } block followed (even an empty one)
  std::vector<StmtId> body;  // the block's statements, in order (empty without a block)
};

// A comment, kept for the formatter: its position and its text from '#' to the end of the line.
struct CommentRecord {
  std::uint32_t line = 1;
  std::uint32_t column = 1;
  std::string text;  // std::string(token.text), '#' included
};

// A parsed file. statements[root] is the one top-level statement.
struct SyntaxTree {
  std::vector<Statement> statements;
  std::vector<Expr> exprs;  // every argument's nodes, all statements sharing one vector
  std::vector<CommentRecord> comments;
  StmtId root = 0;
};

// Parses a whole file. tokens is the output of tokenize() (ends with End).
// Success: returns true; out holds the tree; diagnostics is unchanged.
// Failure: returns false and appends exactly one Diagnostic (the first error); out is unspecified.
// out must be empty on entry (a default-constructed SyntaxTree). Never throws for bad input.
bool parse_file(std::span<const Token> tokens, SyntaxTree& out,
                std::vector<Diagnostic>& diagnostics);

}  // namespace cad::lang
