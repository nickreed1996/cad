// parser.cpp — implementation of parse_file() in "cad/lang/parser.hpp": the grammar, the statement
// order, the comment rule, the separator rule and the error policy are those documented there. One
// function per grammar rule; each returns true on success and, on failure, has already appended the
// one Diagnostic, so callers only propagate the failure and never add a message of their own.
#include "cad/lang/parser.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"

namespace cad::lang {
namespace {

// How many blocks may be open at once. Opening one more is an error, which bounds the recursion:
// every nested statement is behind an open block.
constexpr int kMaxOpenBlocks = 64;

// True for the two separator tokens of the grammar (rule `sep`).
bool is_sep(TokenKind kind) { return kind == TokenKind::Newline || kind == TokenKind::Semicolon; }

// The state of one parse: the token stream, where it is read, the tree being built, the vector the
// one diagnostic is appended to, and how many blocks are open.
struct Parser {
  std::span<const Token> tokens;
  SyntaxTree& out;
  std::vector<Diagnostic>& diagnostics;
  std::size_t pos = 0;
  int open_blocks = 0;

  // The token to look at next. Comment tokens are consumed here, so they are never seen again and
  // pos is left on the token returned. The last token is always End, which is not a Comment, so pos
  // stays in range.
  const Token& peek() {
    while (tokens[pos].kind == TokenKind::Comment) ++pos;
    return tokens[pos];
  }

  // Consumes separators, wherever the grammar has { sep }.
  void skip_seps() {
    while (is_sep(peek().kind)) ++pos;
  }

  // Appends the one diagnostic for a failure at `token` and returns the failure. An Error token
  // carries its own message, which is what gets reported.
  bool fail(const Token& token, std::string message) {
    if (token.kind == TokenKind::Error) message = std::string(token.message);
    diagnostics.push_back(Diagnostic{token.line, token.column, std::move(message)});
    return false;
  }

  bool block(std::vector<StmtId>& body);
  bool statement(StmtId& id);
  bool file();
};

// statement = IDENT { argument } [ "=" expression ] [ block ] ;
// The statement is appended to out.statements before its arguments and block are parsed, which is
// what makes the ids pre-order. Its arguments are juxtaposed, so each ends where parse_expression
// stops; the loop ends at `{`, `}`, a separator or the end of input, the tokens that end an
// argument list, and at the `=` that starts the value (D-010). `id` receives the new statement's id.
// The end position is that of the last token consumed: the keyword while nothing follows it, then
// each argument's last token, then the value's, then the `}` of the block; the open position is the
// block's `{`.
bool Parser::statement(StmtId& id) {
  const Token& keyword = peek();
  if (keyword.kind != TokenKind::Identifier) return fail(keyword, "expected a statement keyword");
  Statement stmt;
  stmt.keyword = std::string(keyword.text);
  stmt.line = keyword.line;
  stmt.column = keyword.column;
  stmt.end_line = keyword.line;
  stmt.end_column = keyword.column;
  out.statements.push_back(std::move(stmt));
  id = static_cast<StmtId>(out.statements.size() - 1);
  ++pos;

  while (true) {
    const Token& token = peek();
    if (token.kind == TokenKind::LBrace || token.kind == TokenKind::RBrace ||
        token.kind == TokenKind::Newline || token.kind == TokenKind::Semicolon ||
        token.kind == TokenKind::Equals || token.kind == TokenKind::End) {
      break;
    }
    if (token.kind == TokenKind::Ampersand) return fail(token, "'&' is reserved for later use");
    const std::optional<ExprId> arg = parse_expression(tokens, pos, out.exprs, diagnostics);
    if (!arg) return false;
    // parse_expression leaves pos on the first token after the expression, so pos - 1 is its last
    // one. It skips Newline and Comment tokens only while a bracket is open, and an argument's last
    // token is never inside an open bracket, so pos - 1 holds that token.
    const Token& last = tokens[pos - 1];
    out.statements[id].end_line = last.line;
    out.statements[id].end_column = last.column;
    out.statements[id].args.push_back(*arg);
  }

  // The value: one expression after `=`, parsed with the same call an argument gets, so its nodes
  // join out.exprs right after the arguments'. Its diagnostic is parse_expression's own when the
  // expression is missing or incomplete. A second `=` or a second expression stays where it is and
  // is the token the caller reports "expected a newline or ';'" at.
  if (peek().kind == TokenKind::Equals) {
    ++pos;
    const std::optional<ExprId> value = parse_expression(tokens, pos, out.exprs, diagnostics);
    if (!value) return false;
    const Token& last = tokens[pos - 1];
    out.statements[id].has_value = true;
    out.statements[id].value = *value;
    out.statements[id].end_line = last.line;
    out.statements[id].end_column = last.column;
  }

  if (peek().kind != TokenKind::LBrace) return true;
  const Token& open_token = peek();
  out.statements[id].open_line = open_token.line;
  out.statements[id].open_column = open_token.column;
  out.statements[id].has_block = true;
  // The body is collected here and moved in afterwards: parsing a child statement appends to
  // out.statements, which can reallocate it and invalidate a reference to one of its elements.
  std::vector<StmtId> body;
  if (!block(body)) return false;
  out.statements[id].body = std::move(body);
  // block() stops at the first `}` it sees and leaves pos just past it, so pos - 1 is that `}`: the
  // statement's last token. A Comment token after it is not part of the statement.
  const Token& close_token = tokens[pos - 1];
  out.statements[id].end_line = close_token.line;
  out.statements[id].end_column = close_token.column;
  return true;
}

// block = "{" { sep } [ statement { sep { sep } statement } { sep } ] "}" ;
// The `{` is the token the parser is looking at. The block's statement ids are appended to `body` in
// order; the caller keeps the statement they belong to, since it is the one holding `body`.
bool Parser::block(std::vector<StmtId>& body) {
  const Token& open_token = peek();
  if (open_blocks >= kMaxOpenBlocks) return fail(open_token, "statements nested too deeply");
  ++open_blocks;
  ++pos;
  while (true) {
    skip_seps();
    const Token& token = peek();
    if (token.kind == TokenKind::RBrace) break;
    if (token.kind == TokenKind::End) return fail(token, "expected '}'");
    StmtId id = 0;
    if (!statement(id)) return false;
    body.push_back(id);
    // A statement ends at a separator or at the `}` that closes this block; anything else is where
    // the next statement was expected to start.
    const Token& after = peek();
    if (is_sep(after.kind) || after.kind == TokenKind::RBrace) continue;
    if (after.kind == TokenKind::End) return fail(after, "expected '}'");
    return fail(after, "expected a newline or ';'");
  }
  ++pos;
  --open_blocks;
  return true;
}

// file = { sep } statement { sep } EOF ;
// Exactly one top-level statement; what follows it must be separators and then the end of input, so
// a second statement or a stray `}` is reported here.
bool Parser::file() {
  skip_seps();
  StmtId id = 0;
  if (!statement(id)) return false;
  out.root = id;
  const Token& after = peek();
  if (!is_sep(after.kind) && after.kind != TokenKind::End) {
    return fail(after, "expected a newline or ';'");
  }
  skip_seps();
  const Token& last = peek();
  if (last.kind != TokenKind::End) return fail(last, "expected end of file");
  return true;
}

}  // namespace

// See the header for the contract.
bool parse_file(std::span<const Token> tokens, SyntaxTree& out,
                std::vector<Diagnostic>& diagnostics) {
  for (const Token& token : tokens) {
    if (token.kind == TokenKind::Comment) {
      out.comments.push_back(CommentRecord{token.line, token.column, std::string(token.text)});
    }
  }
  Parser parser{tokens, out, diagnostics};
  return parser.file();
}

}  // namespace cad::lang
