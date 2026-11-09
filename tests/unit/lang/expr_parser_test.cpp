// expr_parser_test.cpp — acceptance tests for T-018: parse_expression in cad/lang/expr_parser.hpp.
//
// Source text goes through tokenize(), then parse_expression(); trees are compared as to_sexpr()
// strings (format fixed by T-017), errors as "error L:C message".
#include "cad/lang/ast.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

using cad::lang::Diagnostic;
using cad::lang::Expr;
using cad::lang::ExprId;
using cad::lang::Token;
using cad::lang::TokenKind;
namespace l = cad::lang;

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

// The kind of the token where a successful parse stopped.
TokenKind stop(std::string_view src) {
  const Parsed p = run(src);
  return p.root ? p.tokens[p.pos].kind : TokenKind::Error;
}

}  // namespace

CAD_TEST(literals_and_names) {
  CAD_CHECK(parse("8") == "8");
  CAD_CHECK(parse("10mm") == "10mm");
  CAD_CHECK(parse("0.5") == "0.5");
  CAD_CHECK(parse("30deg") == "30deg");
  CAD_CHECK(parse("\"cable_slot\"") == "\"cable_slot\"");
  CAD_CHECK(parse("\"a\\tb\\\"c\"") == "\"a\\tb\\\"c\"");
  CAD_CHECK(parse("mill_3axis") == "mill_3axis");
}

CAD_TEST(paths) {
  CAD_CHECK(parse("cable_slot.floor") == "(. cable_slot floor)");
  CAD_CHECK(parse("a.b.c") == "(. (. a b) c)");
  CAD_CHECK(parse("mount[3]") == "([] mount 3)");
  CAD_CHECK(parse("mount[3].bore") == "(. ([] mount 3) bore)");
  CAD_CHECK(parse("m[i + 1][2]") == "([] ([] m (+ i 1)) 2)");
  CAD_CHECK(parse("a[b.c]") == "([] a (. b c))");
}

CAD_TEST(operator_precedence_and_associativity) {
  CAD_CHECK(parse("1 + 2 * 3") == "(+ 1 (* 2 3))");
  CAD_CHECK(parse("1 * 2 + 3") == "(+ (* 1 2) 3)");
  CAD_CHECK(parse("1 - 2 - 3") == "(- (- 1 2) 3)");
  CAD_CHECK(parse("8 / 2 / 2") == "(/ (/ 8 2) 2)");
  CAD_CHECK(parse("8 / 2 * 2") == "(* (/ 8 2) 2)");
  CAD_CHECK(parse("(1 + 2) * 3") == "(* (+ 1 2) 3)");
  CAD_CHECK(parse("1+2") == "(+ 1 2)");
  CAD_CHECK(parse("w/2-1mm") == "(- (/ w 2) 1mm)");
}

CAD_TEST(unary_signs) {
  CAD_CHECK(parse("+Z") == "(+ Z)");
  CAD_CHECK(parse("-3") == "(- 3)");
  CAD_CHECK(parse("-3 * 2") == "(* (- 3) 2)");
  CAD_CHECK(parse("2 * -3") == "(* 2 (- 3))");
  CAD_CHECK(parse("1 - -2") == "(- 1 (- 2))");
  CAD_CHECK(parse("-(1 + 2)") == "(- (+ 1 2))");
  CAD_CHECK(parse("-a.b") == "(- (. a b))");
}

CAD_TEST(parentheses_and_tuples) {
  CAD_CHECK(parse("(50, 30)") == "(tuple 50 30)");
  CAD_CHECK(parse("(1, (2, 3), 4)") == "(tuple 1 (tuple 2 3) 4)");
  CAD_CHECK(parse("((1))") == "1");
  CAD_CHECK(parse("(x)") == "x");
  CAD_CHECK(parse("(1 + 2, -3)") == "(tuple (+ 1 2) (- 3))");
}

CAD_TEST(calls) {
  CAD_CHECK(parse("block(100, 60, 20)") == "(call block 100 60 20)");
  CAD_CHECK(parse("origin()") == "(call origin)");
  CAD_CHECK(parse("rect(center: (50, 30), size: (40, 12))") ==
            "(call rect center:(tuple 50 30) size:(tuple 40 12))");
  CAD_CHECK(parse("grid(2, pitch: 10mm)") == "(call grid 2 pitch:10mm)");
  CAD_CHECK(parse("f(x)") == "(call f x)");
  CAD_CHECK(parse("f(x: y)") == "(call f x:y)");
  CAD_CHECK(parse("f(x + 1)") == "(call f (+ x 1))");
  CAD_CHECK(parse("lib.grid(1)") == "(call (. lib grid) 1)");
  CAD_CHECK(parse("m[2](3)") == "(call ([] m 2) 3)");
  CAD_CHECK(parse("f(g(1), h())") == "(call f (call g 1) (call h))");
  CAD_CHECK(parse("2 * f(1)") == "(* 2 (call f 1))");
}

CAD_TEST(where_parsing_stops) {
  // Arguments of a statement are juxtaposed: each parse stops at the next argument or separator.
  CAD_CHECK(parse("depth 8") == "depth");
  CAD_CHECK(stop("depth 8") == TokenKind::Number);
  CAD_CHECK(stop("tapped \"M5x0.8\"") == TokenKind::String);
  CAD_CHECK(stop("8 {") == TokenKind::LBrace);
  CAD_CHECK(stop("8 }") == TokenKind::RBrace);
  CAD_CHECK(stop("8; x") == TokenKind::Semicolon);
  CAD_CHECK(stop("8") == TokenKind::End);
  CAD_CHECK(parse("x\n+1") == "x");
  CAD_CHECK(stop("x\n+1") == TokenKind::Newline);
  CAD_CHECK(stop("x # note") == TokenKind::Comment);
  CAD_CHECK(parse("f(1).x") == "(call f 1)");
  CAD_CHECK(stop("f(1).x") == TokenKind::Dot);
  CAD_CHECK(stop("a = 1") == TokenKind::Equals);
  CAD_CHECK(stop("(1, 2) z") == TokenKind::Identifier);
}

CAD_TEST(newlines_and_comments_inside_brackets) {
  CAD_CHECK(parse("rect(center: (50, 30),\n     size: (40, 12))") ==
            "(call rect center:(tuple 50 30) size:(tuple 40 12))");
  CAD_CHECK(parse("f(\n  1, # first\n  2\n)") == "(call f 1 2)");
  CAD_CHECK(parse("m[\n2\n]") == "([] m 2)");
  CAD_CHECK(parse("(1,\r\n2)") == "(tuple 1 2)");
  CAD_CHECK(parse("(1\n+\n2)") == "(+ 1 2)");
  CAD_CHECK(parse("f(x\n:\ny)") == "(call f x:y)");
  // After the closing bracket the depth is 0 again, so a newline ends the expression.
  CAD_CHECK(stop("(1,\n2)\n+3") == TokenKind::Newline);
}

CAD_TEST(node_positions) {
  {
    const Parsed p = run("  a + b");
    CAD_REQUIRE(p.root.has_value());
    CAD_CHECK(p.nodes[*p.root].line == 1 && p.nodes[*p.root].column == 3);  // binary: lhs
  }
  {
    const Parsed p = run("f(a,\n  -b)");
    CAD_REQUIRE(p.root.has_value());
    const Expr& call = p.nodes[*p.root];
    CAD_CHECK(call.line == 1 && call.column == 1);
    CAD_REQUIRE(call.children.size() == 3);
    const Expr& neg = p.nodes[call.children[2]];
    CAD_CHECK(neg.line == 2 && neg.column == 3);  // unary: the sign
    const Expr& b = p.nodes[neg.children[0]];
    CAD_CHECK(b.line == 2 && b.column == 4);
  }
  {
    const Parsed p = run("x (1, 2)");  // only its tokens are used: parse the tuple from token 1
    std::vector<Expr> nodes;
    std::vector<Diagnostic> diags;
    std::size_t pos = 1;
    const std::optional<ExprId> t = l::parse_expression(p.tokens, pos, nodes, diags);
    CAD_REQUIRE(t.has_value());
    CAD_CHECK(nodes[*t].column == 3);  // tuple: its '('
  }
  {
    const Parsed p = run("( 3 )");  // a parenthesized expression has no node of its own
    CAD_REQUIRE(p.root.has_value());
    CAD_CHECK(p.nodes[*p.root].column == 3);
  }
  {
    const Parsed p = run("(a\n  .b\n  [1])");  // member and index: the base's position, not the '.' or '['
    CAD_REQUIRE(p.root.has_value());
    const Expr& index = p.nodes[*p.root];
    CAD_CHECK(index.line == 1 && index.column == 2);
    const Expr& member = p.nodes[index.children[0]];
    CAD_CHECK(member.line == 1 && member.column == 2);
  }
  {
    const Parsed p = run("a.b[1]");
    CAD_REQUIRE(p.root.has_value());
    CAD_CHECK(p.nodes[*p.root].column == 1);  // index -> member -> name: all at the base
  }
}

CAD_TEST(nodes_are_post_order_and_appended) {
  for (const char* src : {"rect(center: (50, 30), size: (40, 12))", "1 + 2 * -3", "a.b[c + 1](d, e: f)",
                          "((1, 2), (3, (4, 5)))"}) {
    Parsed p;
    p.tokens = l::tokenize(src);
    Expr existing;
    existing.text = "keep";
    p.nodes.push_back(existing);  // existing contents stay untouched
    p.diags.push_back(Diagnostic{9, 9, "old"});
    p.root = l::parse_expression(p.tokens, p.pos, p.nodes, p.diags);
    CAD_REQUIRE(p.root.has_value());
    CAD_CHECK(*p.root == p.nodes.size() - 1);
    CAD_CHECK(p.nodes[0].text == "keep");
    CAD_CHECK(p.diags.size() == 1 && p.diags[0].message == "old");
    for (std::size_t i = 1; i < p.nodes.size(); ++i) {
      for (const ExprId c : p.nodes[i].children) {
        CAD_CHECK(c >= 1 && c < i);
      }
    }
    // Every new node is reachable from the root exactly once (no stray nodes on success).
    std::vector<int> seen(p.nodes.size(), 0);
    std::vector<ExprId> stack{*p.root};
    while (!stack.empty()) {
      const ExprId id = stack.back();
      stack.pop_back();
      ++seen[id];
      for (const ExprId c : p.nodes[id].children) stack.push_back(c);
    }
    for (std::size_t i = 1; i < seen.size(); ++i) CAD_CHECK(seen[i] == 1);
  }
}

CAD_TEST(error_messages_and_positions) {
  CAD_CHECK(parse("") == "error 1:1 expected an expression");
  CAD_CHECK(parse(")") == "error 1:1 expected an expression");
  CAD_CHECK(parse("1 +") == "error 1:4 expected an expression");
  CAD_CHECK(parse("1 + \n 2") == "error 1:5 expected an expression");
  CAD_CHECK(parse("\"open") == "error 1:1 unterminated string");
  CAD_CHECK(parse("1 * \"bad\\q\"") == "error 1:5 invalid escape");
  CAD_CHECK(parse("a.") == "error 1:3 expected a name after '.'");
  CAD_CHECK(parse("a.3") == "error 1:3 expected a name after '.'");
  CAD_CHECK(parse("m[1") == "error 1:4 expected ']'");
  CAD_CHECK(parse("m[1, 2]") == "error 1:4 expected ']'");
  CAD_CHECK(parse("f(1 2)") == "error 1:5 expected ',' or ')'");
  CAD_CHECK(parse("(1 2)") == "error 1:4 expected ',' or ')'");
  CAD_CHECK(parse("f(1,)") == "error 1:5 expected an expression");
  CAD_CHECK(parse("f(,)") == "error 1:3 expected an expression");
  CAD_CHECK(parse("()") == "error 1:2 expected an expression");
  CAD_CHECK(parse("- -3") == "error 1:3 expected an expression");
  CAD_CHECK(parse("f(x:)") == "error 1:5 expected an expression");
  CAD_CHECK(parse("&") == "error 1:1 expected an expression");
  CAD_CHECK(parse("(1") == "error 1:3 expected ',' or ')'");
  CAD_CHECK(parse("(1\n") == "error 2:1 expected ',' or ')'");
  CAD_CHECK(parse("{") == "error 1:1 expected an expression");
  CAD_CHECK(parse("\n1") == "error 1:1 expected an expression");
  CAD_CHECK(parse("1 * \xff") == "error 1:5 unexpected character");
}

CAD_TEST(nesting_limit) {
  const auto nested = [](int n, char open, char close) {
    std::string s;
    for (int i = 0; i < n; ++i) s += open;
    s += '1';
    for (int i = 0; i < n; ++i) s += close;
    return s;
  };
  CAD_CHECK(parse(nested(64, '(', ')')) == "1");
  CAD_CHECK(parse(nested(65, '(', ')')) == "error 1:65 expression nested too deeply");
  CAD_CHECK(parse(nested(100000, '(', ')')) == "error 1:65 expression nested too deeply");
  // Index and call brackets count too.
  std::string idx = "a";
  for (int i = 0; i < 64; ++i) idx += "[a";
  idx += std::string(64, ']');
  CAD_CHECK(parse(idx).rfind("([] ", 0) == 0);
  std::string deep = "a";
  for (int i = 0; i < 65; ++i) deep += "[a";
  deep += std::string(65, ']');
  CAD_CHECK(parse(deep) == "error 1:" + std::to_string(2 + 64 * 2) + " expression nested too deeply");
  std::string calls;
  for (int i = 0; i < 65; ++i) calls += "f(";
  calls += std::string(65, ')');
  CAD_CHECK(parse(calls) == "error 1:" + std::to_string(2 + 64 * 2) + " expression nested too deeply");
}

CAD_TEST(random_input_never_crashes) {
  // Random short strings over the expression alphabet: every parse either succeeds with no
  // diagnostic and a valid stop position, or fails with exactly one diagnostic.
  const std::string alphabet = "ab1.,:()[]+-*/ \n#\"&{";
  cad_test::Rng rng(0xe7a9u);
  int bad = 0;
  for (int iter = 0; iter < 30000; ++iter) {
    std::string src;
    const std::size_t len = rng.next_u64() % 24;
    for (std::size_t i = 0; i < len; ++i) src += alphabet[rng.next_u64() % alphabet.size()];
    Parsed p;
    p.tokens = l::tokenize(src);
    p.root = l::parse_expression(p.tokens, p.pos, p.nodes, p.diags);
    if (p.root) {
      if (!p.diags.empty() || p.pos >= p.tokens.size() || *p.root != p.nodes.size() - 1) ++bad;
    } else if (p.diags.size() != 1) {
      ++bad;
    }
  }
  CAD_CHECK(bad == 0);
}
