// statement_value_test.cpp — acceptance tests for T-106: a statement may end in `= expression`
// (D-010, docs/lang/grammar.md), in the parser (parser.hpp/.cpp) and the formatter (format.cpp).
//
// - parsing: a value after the arguments and before the block, with no arguments, as a tuple, a call,
//   a negative or a multi-line expression; has_value and value; the statement's end position;
// - errors: no expression after `=`, a second `=`, a second expression, `&` still reserved;
// - formatting: ` = ` with one space each side, after the arguments and before the block, comments
//   kept; formatting is idempotent and keeps the tree, for hand-written and random statements.
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace l = cad::lang;
using l::Diagnostic;
using l::StmtId;
using l::SyntaxTree;

namespace {

// Keyword, arguments, "= value" and block, positions left out.
void shape(const SyntaxTree& t, StmtId id, std::string& out) {
  const l::Statement& s = t.statements[id];
  out += "(" + s.keyword;
  for (const l::ExprId a : s.args) out += " " + l::to_sexpr(t.exprs, a);
  if (s.has_value) out += " = " + l::to_sexpr(t.exprs, s.value);
  if (s.has_block) {
    out += " {";
    for (std::size_t i = 0; i < s.body.size(); ++i) {
      out += i == 0 ? "" : " ";
      shape(t, s.body[i], out);
    }
    out += "}";
  }
  out += ")";
}

struct Result {
  bool ok = false;
  SyntaxTree tree;
  std::vector<Diagnostic> diags;
};

Result run(std::string_view src) {
  Result r;
  r.ok = l::parse_file(l::tokenize(src), r.tree, r.diags);
  return r;
}

// The tree's shape, or "error L:C message".
std::string parse(std::string_view src) {
  const Result r = run(src);
  if (!r.ok) {
    if (r.diags.size() != 1) return "BAD: diagnostics";
    return "error " + std::to_string(r.diags[0].line) + ":" + std::to_string(r.diags[0].column) + " " +
           r.diags[0].message;
  }
  std::string out;
  shape(r.tree, r.tree.root, out);
  return out;
}

std::string fmt(std::string_view src) {
  const Result r = run(src);
  return r.ok ? l::format_file(r.tree) : "<parse error>";
}

struct Lcg {
  std::uint64_t s;
  std::uint32_t next(std::uint32_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  }
};

std::string gen_expr(Lcg& g, int depth) {
  static const char* const kLeaves[] = {"1", "2mm", "0.5", "a", "b.c", "x[2]", "\"s\"", "1e-07"};
  if (depth == 0 || g.next(3) == 0) return kLeaves[g.next(8)];
  switch (g.next(5)) {
    case 0: return gen_expr(g, depth - 1) + " + " + gen_expr(g, depth - 1);
    case 1: return "-(" + gen_expr(g, depth - 1) + ")";
    case 2: return "(" + gen_expr(g, depth - 1) + ", " + gen_expr(g, depth - 1) + ")";
    case 3: return "f(" + gen_expr(g, depth - 1) + ", k: " + gen_expr(g, depth - 1) + ")";
    default: return "(" + gen_expr(g, depth - 1) + ") * " + gen_expr(g, depth - 1);
  }
}

std::string gen_stmt(Lcg& g, int depth) {
  static const char* const kWords[] = {"param", "op", "depth", "x"};
  std::string s = kWords[g.next(4)];
  const std::uint32_t nargs = g.next(3);
  for (std::uint32_t i = 0; i < nargs; ++i) s += " " + std::string(g.next(2) == 0 ? "w" : "(-1)");
  if (g.next(2) == 0) s += (g.next(2) == 0 ? " = " : "=") + gen_expr(g, 3);
  if (depth > 0 && g.next(3) == 0) {
    s += " {";
    const std::uint32_t n = g.next(3);
    for (std::uint32_t i = 0; i < n; ++i) s += (i == 0 ? " " : "; ") + gen_stmt(g, depth - 1);
    s += " }";
  }
  if (g.next(4) == 0) s += "  # note\n";
  return s;
}

}  // namespace

CAD_TEST(values_parse) {
  CAD_CHECK(parse("param wall = 2mm") == "(param wall = 2mm)");
  CAD_CHECK(parse("width = 3") == "(width = 3)");
  CAD_CHECK(parse("param w=2mm") == "(param w = 2mm)");
  CAD_CHECK(parse("x = (1, 2)") == "(x = (tuple 1 2))");
  CAD_CHECK(parse("x = -a.b[2] * f(1, k: 2)") == "(x = (* (- ([] (. a b) 2)) (call f 1 k:2)))");
  CAD_CHECK(parse("op hole \"h\" = 3 { depth 1 }") == "(op hole \"h\" = 3 {(depth 1)})");
  CAD_CHECK(parse("op a = 1 {}") == "(op a = 1 {})");
  CAD_CHECK(parse("part p {\n  param a = 1; param b = a * 2\n  depth b\n}") ==
            "(part p {(param a = 1) (param b = (* a 2)) (depth b)})");
  // A value can wrap inside brackets like an argument.
  CAD_CHECK(parse("x = f(1,\n  2)") == "(x = (call f 1 2))");
  // Without a value nothing changes.
  CAD_CHECK(parse("depth 8 { a }") == "(depth 8 {(a)})");
}

CAD_TEST(value_records) {
  const Result r = run("part p {\n  param wall = f(1,\n    2)\n  op a = 3 {\n  }\n  depth 4\n}\n");
  CAD_REQUIRE(r.ok);
  const SyntaxTree& t = r.tree;
  CAD_REQUIRE(t.statements.size() == 4u);
  const l::Statement& param = t.statements[1];
  CAD_CHECK(param.has_value && param.args.size() == 1u && !param.has_block);
  CAD_CHECK(l::to_sexpr(t.exprs, param.value) == "(call f 1 2)");
  // The end is the value's last token, the ')' on line 3.
  CAD_CHECK(param.end_line == 3u && param.end_column == 6u);
  const l::Statement& op = t.statements[2];
  CAD_CHECK(op.has_value && op.has_block && op.open_line == 4u && op.open_column == 12u);
  CAD_CHECK(op.end_line == 5u && op.end_column == 3u);
  const l::Statement& depth = t.statements[3];
  CAD_CHECK(!depth.has_value && depth.value == 0u);
  // The value's nodes follow the arguments' in the shared vector, children first.
  CAD_CHECK(param.value > param.args[0]);
}

CAD_TEST(value_errors) {
  CAD_CHECK(parse("x =") == "error 1:4 expected an expression");
  CAD_CHECK(parse("x = \n 1") == "error 1:5 expected an expression");
  CAD_CHECK(parse("part { x = }") == "error 1:12 expected an expression");
  CAD_CHECK(parse("x = { a }") == "error 1:5 expected an expression");
  CAD_CHECK(parse("x = 1 = 2") == "error 1:7 expected a newline or ';'");
  CAD_CHECK(parse("part { x = 1 2 }") == "error 1:14 expected a newline or ';'");
  CAD_CHECK(parse("part { x == 1 }") == "error 1:11 expected an expression");
  CAD_CHECK(parse("x = a & b") == "error 1:7 expected a newline or ';'");
  // & is still reserved.
  CAD_CHECK(parse("edges a & b") == "error 1:9 '&' is reserved for later use");
  CAD_CHECK(parse("x a & b = 1") == "error 1:5 '&' is reserved for later use");
}

CAD_TEST(values_format) {
  CAD_CHECK(fmt("param wall=2mm") == "param wall = 2mm\n");
  CAD_CHECK(fmt("part p { param wall=2.50mm; x = (1,2); y=-1; z = ((1+2))*3; w=a-(b-c) }") ==
            "part p {\n  param wall = 2.5mm\n  x = (1, 2)\n  y = -1\n  z = (1 + 2) * 3\n  w = a - (b - c)\n}\n");
  // Arguments keep their own wrapping rules; the value is never wrapped for merging.
  CAD_CHECK(fmt("move 3 (-4) = -5") == "move 3 (-4) = -5\n");
  CAD_CHECK(fmt("place (a) (1, 2) = (3, 4)") == "place (a) (1, 2) = (3, 4)\n");
  // Before the block.
  CAD_CHECK(fmt("op hole \"h\"=3 {depth 1}") == "op hole \"h\" = 3 {\n  depth 1\n}\n");
  CAD_CHECK(fmt("op a = 1 { }") == "op a = 1 {}\n");
  // Comments: trailing the header line, and inside a multi-line value.
  CAD_CHECK(fmt("part p {\n  param a = 1 # one\n  x = f(1, # first\n    2) # second\n}\n") ==
            "part p {\n  param a = 1  # one\n  # first\n  x = f(1, 2)  # second\n}\n");
}

CAD_TEST(format_keeps_tree_and_is_idempotent) {
  Lcg g{0x5EED106ULL};
  int checked = 0;
  for (int trial = 0; trial < 400; ++trial) {
    const std::string src = "part p {\n  " + gen_stmt(g, 2) + "\n  " + gen_stmt(g, 2) + "\n}\n";
    const std::string before = parse(src);
    CAD_REQUIRE(before.rfind("error", 0) != 0);
    const std::string once = fmt(src);
    CAD_CHECK(parse(once) == before);
    CAD_CHECK(fmt(once) == once);
    checked += before.find(" = ") != std::string::npos ? 1 : 0;
  }
  CAD_CHECK(checked > 200);
}
