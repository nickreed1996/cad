// list_expr_test.cpp — acceptance tests for T-223: the list expression `[e0, e1, ...]`
// (ExprKind::List; docs/lang/grammar.md; SPEC §3.4.2 writes `skip [2]`).
//
// - parse_expression: a list is a primary, one element or more, placed at its '['; elements are
//   whole expressions; newlines are skipped inside it; lists nest and sit inside tuples and calls;
// - a '[' after a name is still an index, not a list;
// - errors: empty, trailing comma, missing ']', nested too deeply;
// - to_sexpr prints (list ...), format_expr prints [a, b] and the text parses back to the same tree;
// - parse_file: `skip [2, 5]` is a statement with one List argument, and format_file keeps it;
// - evaluate: a list has no value (unsupported, at the list's node).
#include "cad/lang/ast.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using cad::lang::Diagnostic;
using cad::lang::Expr;
using cad::lang::ExprId;
using cad::lang::ExprKind;
using cad::lang::Token;
using cad::lang::TokenKind;
namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct Parsed {
  std::vector<Token> tokens;
  std::vector<Expr> nodes;
  std::vector<Diagnostic> diags;
  std::optional<ExprId> root;
  std::size_t pos = 0;
};

Parsed run(std::string_view src) {
  Parsed p;
  p.tokens = l::tokenize(src);
  p.root = l::parse_expression(p.tokens, p.pos, p.nodes, p.diags);
  return p;
}

// The tree as an S-expression, or "error L:C message".
std::string parse(std::string_view src) {
  const Parsed p = run(src);
  if (!p.root) {
    if (p.diags.size() != 1) return "BAD: " + std::to_string(p.diags.size()) + " diagnostics";
    const Diagnostic& d = p.diags[0];
    return "error " + std::to_string(d.line) + ":" + std::to_string(d.column) + " " + d.message;
  }
  if (!p.diags.empty()) return "BAD: diagnostics on success";
  return l::to_sexpr(p.nodes, *p.root);
}

// The canonical text, and whether parsing that text gives the same tree again.
std::string fmt(std::string_view src) {
  const Parsed p = run(src);
  if (!p.root) return "PARSE ERROR";
  const std::string text = l::format_expr(p.nodes, *p.root);
  const Parsed again = run(text);
  if (!again.root || l::to_sexpr(again.nodes, *again.root) != l::to_sexpr(p.nodes, *p.root))
    return "NO ROUND TRIP: " + text;
  return text;
}

}  // namespace

CAD_TEST(a_list_is_a_primary) {
  CAD_CHECK(parse("[2]") == "(list 2)");
  CAD_CHECK(parse("[2, 5]") == "(list 2 5)");
  CAD_CHECK(parse("[1,2,3,4]") == "(list 1 2 3 4)");
  // Elements are whole expressions.
  CAD_CHECK(parse("[n - 1, 2 * k, -3, \"s\", 4mm]") == "(list (- n 1) (* 2 k) (- 3) \"s\" 4mm)");
  CAD_CHECK(parse("[a.b, m[2], f(1), (1, 2)]") == "(list (. a b) ([] m 2) (call f 1) (tuple 1 2))");
  // One element is still a list (unlike parentheses, which then make no node).
  CAD_CHECK(parse("[(2)]") == "(list 2)");
  CAD_CHECK(parse("([2])") == "(list 2)");
  // Lists nest, and sit inside tuples, calls and operators like any primary.
  CAD_CHECK(parse("[[1, 2], [3]]") == "(list (list 1 2) (list 3))");
  CAD_CHECK(parse("([1], [2, 3])") == "(tuple (list 1) (list 2 3))");
  CAD_CHECK(parse("f([1, 2], skip: [3])") == "(call f (list 1 2) skip:(list 3))");
  CAD_CHECK(parse("-[1]") == "(- (list 1))");
  CAD_CHECK(parse("[1] + [2]") == "(+ (list 1) (list 2))");
  CAD_CHECK(parse("2 * [1, 2]") == "(* 2 (list 1 2))");
  // Newlines inside the brackets are skipped.
  CAD_CHECK(parse("[\n  1,\n  2\n]") == "(list 1 2)");
}

CAD_TEST(position_and_stop) {
  // The node is at its '[' and holds the elements in order; the parse stops after the ']'.
  const Parsed p = run("  [7, x] y");
  CAD_REQUIRE(p.root.has_value());
  const Expr& e = p.nodes[*p.root];
  CAD_CHECK(e.kind == ExprKind::List && e.line == 1u && e.column == 3u);
  CAD_REQUIRE(e.children.size() == 2u);
  CAD_CHECK(p.nodes[e.children[0]].kind == ExprKind::Number && p.nodes[e.children[1]].kind == ExprKind::Name);
  CAD_CHECK(e.text.empty() && e.arg_names.empty());
  CAD_CHECK(p.tokens[p.pos].kind == TokenKind::Identifier && p.tokens[p.pos].text == "y");
  const Parsed q = run("f(\n  1,\n   [2])");
  CAD_REQUIRE(q.root.has_value());
  const Expr& list = q.nodes[q.nodes[*q.root].children[2]];
  CAD_CHECK(list.kind == ExprKind::List && list.line == 3u && list.column == 4u);
}

CAD_TEST(a_bracket_after_a_name_is_an_index) {
  CAD_CHECK(parse("m[2]") == "([] m 2)");
  CAD_CHECK(parse("m [2]") == "([] m 2)");
  CAD_CHECK(parse("m[2][3]") == "([] ([] m 2) 3)");
  CAD_CHECK(parse("m[[2]]") == "([] m (list 2))");
  // An index holds one expression: a comma there is still an error.
  CAD_CHECK(parse("m[1, 2]") == "error 1:4 expected ']'");
  // After a list nothing is indexed: the parse stops at the second '['.
  const Parsed p = run("[1][2]");
  CAD_REQUIRE(p.root.has_value());
  CAD_CHECK(l::to_sexpr(p.nodes, *p.root) == "(list 1)" && p.tokens[p.pos].kind == TokenKind::LBracket);
  // Nor after a number or a call.
  const Parsed q = run("f(1)[2]");
  CAD_REQUIRE(q.root.has_value());
  CAD_CHECK(l::to_sexpr(q.nodes, *q.root) == "(call f 1)" && q.tokens[q.pos].kind == TokenKind::LBracket);
}

CAD_TEST(errors) {
  CAD_CHECK(parse("[]") == "error 1:2 expected an expression");
  CAD_CHECK(parse("[1,]") == "error 1:4 expected an expression");
  CAD_CHECK(parse("[,1]") == "error 1:2 expected an expression");
  CAD_CHECK(parse("[1 2]") == "error 1:4 expected ',' or ']'");
  CAD_CHECK(parse("[1") == "error 1:3 expected ',' or ']'");
  CAD_CHECK(parse("[1)") == "error 1:3 expected ',' or ']'");
  CAD_CHECK(parse("(1]") == "error 1:3 expected ',' or ')'");
  CAD_CHECK(parse("[1, [2, 3)") == "error 1:10 expected ',' or ']'");
  CAD_CHECK(parse("]") == "error 1:1 expected an expression");
  // Brackets count toward the nesting limit of 64 like parentheses and indexes.
  std::string deep;
  for (int i = 0; i < 64; ++i) deep += '[';
  deep += '1';
  for (int i = 0; i < 64; ++i) deep += ']';
  CAD_CHECK(parse(deep).rfind("(list (list ", 0) == 0);
  CAD_CHECK(parse("[" + deep + "]") == "error 1:65 expression nested too deeply");
  std::string mixed = "(";
  for (int i = 0; i < 63; ++i) mixed += '[';
  mixed += "[1]";
  CAD_CHECK(parse(mixed) == "error 1:65 expression nested too deeply");
}

CAD_TEST(formatted) {
  CAD_CHECK(fmt("[2]") == "[2]");
  CAD_CHECK(fmt("[ 2 ,5 ]") == "[2, 5]");
  CAD_CHECK(fmt("[\n1,\n2\n]") == "[1, 2]");
  CAD_CHECK(fmt("[n-1, (2*k), -3, \"s\", 4mm]") == "[n - 1, 2 * k, -3, \"s\", 4mm]");
  CAD_CHECK(fmt("[[1,2],[3]]") == "[[1, 2], [3]]");
  CAD_CHECK(fmt("([1],[2,3])") == "([1], [2, 3])");
  CAD_CHECK(fmt("f([1,2],skip:[3])") == "f([1, 2], skip: [3])");
  CAD_CHECK(fmt("m[[2]]") == "m[[2]]");
  CAD_CHECK(fmt("[(1, 2), a.b, m[2]]") == "[(1, 2), a.b, m[2]]");
  CAD_CHECK(fmt("2 * [1] + [2]") == "2 * [1] + [2]");
  CAD_CHECK(fmt("-[1]") == "-[1]");
  CAD_CHECK(fmt("[(2)]") == "[2]");
}

CAD_TEST(in_a_statement) {
  const std::string src = "part \"p\" {\n"
                          "  op hole \"m[1..6]\" {\n"
                          "    skip [2, 5]\n"
                          "    skip [ 3 ]\n"
                          "    keep 1 [2] [3,\n      4]\n"
                          "  }\n"
                          "}\n";
  l::SyntaxTree tree;
  std::vector<Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  CAD_REQUIRE(d.empty());
  const l::Statement& op = tree.statements[tree.statements[tree.root].body[0]];
  CAD_REQUIRE(op.body.size() == 3u);
  const l::Statement& skip = tree.statements[op.body[0]];
  CAD_REQUIRE(skip.keyword == "skip" && skip.args.size() == 1u && !skip.has_value && !skip.has_block);
  CAD_CHECK(l::to_sexpr(tree.exprs, skip.args[0]) == "(list 2 5)");
  CAD_CHECK(tree.exprs[skip.args[0]].line == 3u && tree.exprs[skip.args[0]].column == 10u);
  CAD_CHECK(skip.end_line == 3u && skip.end_column == 15u);
  // Several arguments: a list after a number is its own argument.
  const l::Statement& keep = tree.statements[op.body[2]];
  CAD_REQUIRE(keep.args.size() == 3u);
  CAD_CHECK(l::to_sexpr(tree.exprs, keep.args[1]) == "(list 2)" &&
            l::to_sexpr(tree.exprs, keep.args[2]) == "(list 3 4)");
  CAD_CHECK(keep.end_line == 6u);
  CAD_CHECK(l::format_file(tree) == "part \"p\" {\n"
                                    "  op hole \"m[1..6]\" {\n"
                                    "    skip [2, 5]\n"
                                    "    skip [3]\n"
                                    "    keep 1 [2] [3, 4]\n"
                                    "  }\n"
                                    "}\n");
  // An empty list is an error in a file too.
  l::SyntaxTree bad;
  std::vector<Diagnostic> bd;
  CAD_CHECK(!l::parse_file(l::tokenize("part \"p\" {\n  skip []\n}\n"), bad, bd));
  CAD_REQUIRE(bd.size() == 1u);
  CAD_CHECK(bd[0].line == 2u && bd[0].column == 9u && bd[0].message == "expected an expression");
}

CAD_TEST(a_list_has_no_value) {
  const Parsed p = run("[1, 2]");
  CAD_REQUIRE(p.root.has_value());
  const m::EvalResult r = m::evaluate(p.nodes, *p.root, std::span<const m::Param>{});
  CAD_CHECK(r.error == m::EvalError::unsupported && r.at == *p.root);
  const Parsed q = run("1 + [2]");
  CAD_REQUIRE(q.root.has_value());
  const m::EvalResult s = m::evaluate(q.nodes, *q.root, std::span<const m::Param>{});
  CAD_CHECK(s.error == m::EvalError::unsupported && q.nodes[s.at].kind == ExprKind::List);
}
