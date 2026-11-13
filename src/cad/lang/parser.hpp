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
// Statement value: the rule is `statement = IDENT { argument } [ "=" expression ] [ block ]`
// (D-010), so `param wall = 2mm` is the statement `param` with the argument `wall` and the value
// `2mm`. At most one `=` per statement: the argument loop stops at it, and the expression after it is
// parsed by parse_expression exactly like an argument, so its nodes join the same vector as the
// arguments'. A second `=` or a second expression is not consumed here; the caller ends the statement
// at it with "expected a newline or ';'". This parser does not know which keywords may carry a value.
//
// Statement order: a statement is appended to SyntaxTree::statements when its keyword is read,
// before its arguments and block are parsed (pre-order). SyntaxTree::root is therefore statement 0,
// the one top-level statement, and a parent's StmtId is smaller than each of its children's; its
// body is filled while its block is parsed.
//
// Positions: each statement records where it starts (line, column of its keyword), where its block's
// `{` is (open_line, open_column) and where it ends (end_line, end_column). The file formatter
// (T-031, T-032) uses the open position and the end position to keep the author's blank lines and to put
// each comment back next to the statement it belongs to. The end is the `}` of the block when there is
// one, else the last token of the value when there is one, else that of the last argument, else the
// keyword.
//
// Comments: SyntaxTree::comments holds every Comment token of the whole stream in source order —
// this includes comments inside brackets, which parse_expression skips but the formatter must keep.
// After that copy, the statement level ignores Comment tokens: wherever this parser looks at the
// next token it first steps over them. A comment always ends at a newline or the end of input, so
// ignoring one never joins two lines.
//
// Separators: Newline and ";" are the separators (grammar rule `sep`). They are skipped where the
// grammar has { sep } — before the top-level statement, around statements inside a block — and
// otherwise they end a statement: a statement's arguments stop at the first `{`, `}`, `=`, separator
// or end of input; after the top-level statement a separator or the end of input is required, and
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

// One statement: keyword, arguments, optional value, optional block, and the positions the
// formatter needs.
struct Statement {
  std::string keyword;       // the leading identifier
  std::uint32_t line = 1;    // position of the keyword token
  std::uint32_t column = 1;
  std::vector<ExprId> args;  // root of each argument, in order, into SyntaxTree::exprs
  bool has_value = false;    // true if "= expression" followed the arguments (D-010)
  ExprId value = 0;          // root of the value, into SyntaxTree::exprs; 0 without a value
  bool has_block = false;    // true if a { } block followed (even an empty one)
  std::vector<StmtId> body;  // the block's statements, in order (empty without a block)
  std::uint32_t end_line = 1;     // position of the statement's last token: the '}' closing its block;
  std::uint32_t end_column = 1;   //   else the last token of its value; else that of its last argument;
  std::uint32_t open_line = 0;    //   else the keyword. 0 and 0 without a block for the open position.
  std::uint32_t open_column = 0;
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
