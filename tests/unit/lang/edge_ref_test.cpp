// edge_ref_test.cpp — acceptance tests for T-309: the edge reference `a & b` (SPEC 3.1: an edge is
// named by the two faces it separates) in the expression parser (expr_parser.cpp), the statement
// parser (parser.cpp), the formatter (expr_format.cpp) and the evaluator (cad/model/eval.hpp).
//
// - `a & b` is a Binary node with op '&', placed at its left operand, with the lowest precedence
//   of all operators and left-associative;
// - it is an expression like any other: a statement argument, a value, a call argument, a list
//   element;
// - the formatter prints it with one space each side and puts back only the parentheses the tree
//   needs; formatting a file keeps the tree;
// - what is still an error, and where;
// - it never evaluates: EvalError::unsupported at the `&` node.
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/model/eval.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct Parsed {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> diags;
  bool ok = false;
};

Parsed parse(std::string_view src) {
  Parsed p;
  p.ok = l::parse_file(l::tokenize(src), p.tree, p.diags);
  return p;
}

// "ok", or "error <line>:<column> <message>" for the first diagnostic.
std::string status(std::string_view src) {
  const Parsed p = parse(src);
  if (p.ok) return "ok";
  if (p.diags.empty()) return "error";
  return "error " + std::to_string(p.diags[0].line) + ":" + std::to_string(p.diags[0].column) + " " + p.diags[0].message;
}

// The tree of an expression, fully parenthesised: (& a b), (+ a b), a.b as (. a b), a[i] as
// ([] a i), a call as (call f x y), a list as (list x y), a tuple as (tuple x y), -a as (neg a).
std::string shape(const std::vector<l::Expr>& nodes, l::ExprId id) {
  const l::Expr& e = nodes[id];
  auto kids = [&](std::size_t from) {
    std::string s;
    for (std::size_t i = from; i < e.children.size(); ++i) s += " " + shape(nodes, e.children[i]);
    return s;
  };
  switch (e.kind) {
    case l::ExprKind::Number:
    case l::ExprKind::Name:
      return l::format_expr(nodes, id);
    case l::ExprKind::String:
      return "\"" + e.text + "\"";
    case l::ExprKind::Member:
      return "(." + kids(0) + " " + e.text + ")";
    case l::ExprKind::Index:
      return "([]" + kids(0) + ")";
    case l::ExprKind::Call:
      return "(call" + kids(0) + ")";
    case l::ExprKind::Unary:
      return std::string(e.op == '-' ? "(neg" : "(pos") + kids(0) + ")";
    case l::ExprKind::Binary:
      return std::string("(") + e.op + kids(0) + ")";
    case l::ExprKind::Tuple:
      return "(tuple" + kids(0) + ")";
    case l::ExprKind::List:
      return "(list" + kids(0) + ")";
  }
  return "?";
}

// The shape of argument k of the first statement of `src`; "!" + status when it does not parse.
std::string arg(std::string_view src, std::size_t k = 0) {
  const Parsed p = parse(src);
  if (!p.ok) return "!" + status(src);
  const l::Statement& s = p.tree.statements[p.tree.root];
  if (k >= s.args.size()) return "!no such argument";
  return shape(p.tree.exprs, s.args[k]);
}

// The formatted text of argument 0 of the first statement.
std::string text(std::string_view src) {
  const Parsed p = parse(src);
  if (!p.ok) return "!" + status(src);
  const l::Statement& s = p.tree.statements[p.tree.root];
  return s.args.empty() ? "!no argument" : l::format_expr(p.tree.exprs, s.args[0]);
}

}  // namespace

CAD_TEST(an_edge_reference_is_a_binary_node) {
  const Parsed p = parse("edge a & b");
  CAD_REQUIRE(p.ok);
  const l::Statement& s = p.tree.statements[p.tree.root];
  CAD_REQUIRE(s.keyword == "edge" && s.args.size() == 1u && !s.has_value);
  const l::Expr& e = p.tree.exprs[s.args[0]];
  CAD_CHECK(e.kind == l::ExprKind::Binary && e.op == '&' && e.children.size() == 2u);
  CAD_CHECK(e.line == 1u && e.column == 6u);  // placed at its left operand, like every Binary
  CAD_CHECK(p.tree.exprs[e.children[0]].text == "a" && p.tree.exprs[e.children[1]].text == "b");
  // The names SPEC 3.1 gives faces.
  CAD_CHECK(arg("edge cable_slot.floor & cable_slot.wall[1]") == "(& (. cable_slot floor) ([] (. cable_slot wall) 1))");
  CAD_CHECK(arg("edge mount[3].bore & top_face.floor") == "(& (. ([] mount 3) bore) (. top_face floor))");
  CAD_CHECK(arg("edge stock.top & stock.side[1]") == "(& (. stock top) ([] (. stock side) 1))");
  // No spaces needed; a newline inside parentheses is skipped as in any expression.
  CAD_CHECK(arg("edge a&b") == "(& a b)");
  CAD_CHECK(arg("edge (a &\n  b)") == "(& a b)");
}

CAD_TEST(precedence_and_grouping) {
  // Lower than + and -, which are lower than * and /.
  CAD_CHECK(arg("x a + b & c") == "(& (+ a b) c)");
  CAD_CHECK(arg("x a & b + c") == "(& a (+ b c))");
  CAD_CHECK(arg("x a * b & c - d / e") == "(& (* a b) (- c (/ d e)))");
  CAD_CHECK(arg("x a & -b") == "(& a (neg b))");
  // Left-associative.
  CAD_CHECK(arg("x a & b & c") == "(& (& a b) c)");
  CAD_CHECK(arg("x a & (b & c)") == "(& a (& b c))");
  // Parentheses group as always.
  CAD_CHECK(arg("x (a & b) + c") == "(+ (& a b) c)");
  CAD_CHECK(arg("x a * (b & c)") == "(* a (& b c))");
  // One argument, not three: the next argument starts where the expression cannot go on.
  CAD_CHECK(arg("x a & b c", 0) == "(& a b)" && arg("x a & b c", 1) == "c");
  CAD_CHECK(arg("x a b & c", 0) == "a" && arg("x a b & c", 1) == "(& b c)");
}

CAD_TEST(an_expression_like_any_other) {
  CAD_CHECK(arg("x f(a & b, c)") == "(call f (& a b) c)");
  CAD_CHECK(arg("x [a & b, c & d]") == "(list (& a b) (& c d))");
  CAD_CHECK(arg("x (a & b, c)") == "(tuple (& a b) c)");
  {  // as a value
    const Parsed p = parse("x = a & b");
    CAD_REQUIRE(p.ok);
    const l::Statement& s = p.tree.statements[p.tree.root];
    CAD_CHECK(s.has_value && s.args.empty() && shape(p.tree.exprs, s.value) == "(& a b)");
  }
  {  // an argument, then a value
    const Parsed p = parse("x a & b = 1");
    CAD_REQUIRE(p.ok);
    const l::Statement& s = p.tree.statements[p.tree.root];
    CAD_CHECK(s.has_value && s.args.size() == 1u && shape(p.tree.exprs, s.args[0]) == "(& a b)");
  }
  // In a block, and before one.
  CAD_CHECK(status("op edge_break \"deburr\" {\n  setup top\n  edge mount[1].bore & top_face.floor\n  size 0.5\n}\n") == "ok");
  CAD_CHECK(status("x a & b { y }") == "ok");
}

CAD_TEST(the_formatter) {
  CAD_CHECK(text("edge a&b") == "a & b");
  CAD_CHECK(text("edge mount[3].bore   &   top_face.floor") == "mount[3].bore & top_face.floor");
  // Only the parentheses the tree needs.
  CAD_CHECK(text("x (a + b) & (c * d)") == "a + b & c * d");
  CAD_CHECK(text("x (a & b) & c") == "a & b & c");
  CAD_CHECK(text("x a & (b & c)") == "a & (b & c)");
  CAD_CHECK(text("x (a & b) + c") == "(a & b) + c");
  CAD_CHECK(text("x a * (b & c)") == "a * (b & c)");
  CAD_CHECK(text("x -(a & b)") == "-(a & b)");
  CAD_CHECK(text("x f(a & b)") == "f(a & b)");
  // A whole file: formatted once it stays as it is, and it still parses to the same shapes.
  const std::string src = "part \"p\" {\n  op edge_break \"deburr\" {\n    setup top\n    edge  mount[1].bore&top_face.floor\n"
                          "    size 0.5\n  }\n}\n";
  const Parsed p = parse(src);
  CAD_REQUIRE(p.ok);
  const std::string once = l::format_file(p.tree);
  CAD_CHECK(once.find("    edge mount[1].bore & top_face.floor\n") != std::string::npos);
  const Parsed q = parse(once);
  CAD_REQUIRE(q.ok);
  CAD_CHECK(l::format_file(q.tree) == once);
  CAD_CHECK(q.tree.exprs.size() == p.tree.exprs.size() && q.tree.statements.size() == p.tree.statements.size());
}

CAD_TEST(what_is_still_an_error) {
  CAD_CHECK(status("edge a &") == "error 1:9 expected an expression");
  CAD_CHECK(status("edge a & }") == "error 1:10 expected an expression");
  CAD_CHECK(status("edge & b") == "error 1:6 expected an expression");
  CAD_CHECK(status("edge a & & b") == "error 1:10 expected an expression");
  CAD_CHECK(status("edge a &\n  b") == "error 1:9 expected an expression");  // no continuation outside brackets
  CAD_CHECK(status("part { x & }") == "error 1:10 expected an expression");
  CAD_CHECK(status("& a") == "error 1:1 expected a statement keyword");
  CAD_CHECK(status("edge a && b") == "error 1:9 expected an expression");
  // The arithmetic operators are as they were.
  CAD_CHECK(arg("x a + b * c") == "(+ a (* b c))" && arg("x a - b - c") == "(- (- a b) c)");
  CAD_CHECK(status("depth - - 3") == "error 1:9 expected an expression");
}

CAD_TEST(it_does_not_evaluate) {
  const std::vector<m::Param> params = {{"a", {2.0, {}}}, {"b", {3.0, {}}}};
  auto eval = [&](std::string_view src) {
    Parsed p = parse(src);
    m::EvalResult r;
    r.error = m::EvalError::unknown_name;
    if (!p.ok) return std::string("!parse");
    const l::ExprId root = p.tree.statements[p.tree.root].args[0];
    r = m::evaluate(p.tree.exprs, root, params);
    if (r.error == m::EvalError::none) return "value " + std::to_string(r.q.value);
    return std::string(r.error == m::EvalError::unsupported ? "unsupported" : "other") +
           (p.tree.exprs[r.at].kind == l::ExprKind::Binary && p.tree.exprs[r.at].op == '&' ? " at &" : " elsewhere");
  };
  // Two numbers either side: still not a number. (Without the rule this would have been 6.)
  CAD_CHECK(eval("x a & b") == "unsupported at &");
  CAD_CHECK(eval("x 2 & 3") == "unsupported at &");
  // The `&` node is reported, not what is under it.
  CAD_CHECK(eval("x nope & b") == "unsupported at &");
  CAD_CHECK(eval("x a & b.c") == "unsupported at &");
  CAD_CHECK(eval("x 1 + (a & b)") == "unsupported at &");
  // Arithmetic is as it was.
  CAD_CHECK(eval("x a * b") == "value 6.000000" && eval("x a + b") == "value 5.000000");
}
