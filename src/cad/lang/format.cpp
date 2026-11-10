// format.cpp — implements format_file() from cad/lang/format.hpp.
//
// Key rules: one recursive pass over the statement tree; the layout, juxtaposition and blank-line
// rules are exactly as documented in that header. Text comes only from the tree and from
// format_expr, so the output depends on nothing but the tree (docs/decisions/D-004).
#include "cad/lang/format.hpp"

#include <cstddef>
#include <string>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace cad::lang {
namespace {

void append_indent(std::string& out, std::size_t depth) { out.append(2 * depth, ' '); }

std::string wrap(const std::string& text) { return "(" + text + ")"; }

// True if the last token of an argument's text is an identifier or `]`, so a `(` written right after
// it would read back as that path's call arguments. A Number (unit suffix included), a String, a
// closing `)` of a call or a group, and a closing `)` of a tuple are all followed legally.
bool ends_where_a_call_would_form(const std::string& text) {
  const std::vector<Token> tokens = tokenize(text);
  if (tokens.size() < 2) return false;  // only the End token
  const TokenKind last = tokens[tokens.size() - 2].kind;
  return last == TokenKind::Identifier || last == TokenKind::RBracket;
}

// The text of every argument, adjusted so two of them cannot merge when the line is parsed again.
// Rule a: an argument from the second on that starts with `+` or `-` is wrapped, or it would join
// the previous argument (`move 3 -4` reads back as the one argument `3 - 4`).
// Rule b, applied right to left because wrapping one argument can make the next rule apply to the
// one before it: an argument starting with `(` forces the argument before it, if that one ends in a
// path, to be wrapped (`p a (1, 2)` reads back as the call `a(1, 2)`).
std::vector<std::string> argument_texts(const SyntaxTree& tree, const Statement& s) {
  std::vector<std::string> texts;
  texts.reserve(s.args.size());
  for (const ExprId arg : s.args) texts.push_back(format_expr(tree.exprs, arg));
  for (std::size_t i = 1; i < texts.size(); ++i) {
    if (!texts[i].empty() && (texts[i][0] == '+' || texts[i][0] == '-'))
      texts[i] = wrap(texts[i]);
  }
  for (std::size_t i = texts.size(); i-- > 1;) {
    if (texts[i][0] == '(' && ends_where_a_call_would_form(texts[i - 1]))
      texts[i - 1] = wrap(texts[i - 1]);
  }
  return texts;
}

// Prints the statement statements[id] at `depth`, with no newline after it.
void print_statement(const SyntaxTree& tree, StmtId id, std::size_t depth, std::string& out) {
  const Statement& s = tree.statements[id];
  append_indent(out, depth);
  out += s.keyword;
  for (const std::string& text : argument_texts(tree, s)) {
    out.push_back(' ');
    out += text;
  }
  if (!s.has_block) return;
  if (s.body.empty()) {
    out.append(" {}");
    return;
  }
  out.append(" {\n");
  for (std::size_t i = 0; i < s.body.size(); ++i) {
    const Statement& child = tree.statements[s.body[i]];
    // One blank line where the source left at least one line between the previous statement's last
    // token and this one's keyword; the first child has no previous statement.
    if (i > 0 && child.line > tree.statements[s.body[i - 1]].end_line + 1) out.push_back('\n');
    print_statement(tree, s.body[i], depth + 1, out);
    out.push_back('\n');
  }
  append_indent(out, depth);
  out.push_back('}');
}

}  // namespace

std::string format_file(const SyntaxTree& tree) {
  std::string out;
  print_statement(tree, tree.root, 0, out);
  out.push_back('\n');
  return out;
}

}  // namespace cad::lang
