// expr_format_test.cpp — acceptance tests for T-026: format_expr in cad/lang/expr_format.hpp.
//
// - exact output for each node kind, the number rule at its boundaries, string escapes and spacing;
// - the parenthesis rule for every pair of operator levels, and hand-built trees the parser cannot
//   spell without parentheses;
// - the round-trip property on random expressions: parse, format, parse again gives the same tree
//   (compared with to_sexpr), the formatted text is consumed completely, and formatting is idempotent.
#include "cad/lang/expr_format.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

using namespace cad::lang;

namespace {

struct Parsed {
  bool ok = false;
  bool consumed_all = false;
  std::vector<Expr> nodes;
  ExprId root = 0;
};

Parsed parse(const std::string& src) {
  Parsed p;
  const std::vector<Token> tokens = tokenize(src);
  std::size_t pos = 0;
  std::vector<Diagnostic> diags;
  const std::optional<ExprId> r = parse_expression(tokens, pos, p.nodes, diags);
  if (!r) return p;
  p.ok = true;
  p.root = *r;
  p.consumed_all = tokens[pos].kind == TokenKind::End;
  return p;
}

// Formats the expression parsed from src, or "<parse error>".
std::string fmt(const std::string& src) {
  const Parsed p = parse(src);
  if (!p.ok) return "<parse error>";
  return format_expr(p.nodes, p.root);
}

ExprId add(std::vector<Expr>& v, Expr e) {
  v.push_back(std::move(e));
  return static_cast<ExprId>(v.size() - 1);
}
Expr name(const char* t) {
  Expr e;
  e.kind = ExprKind::Name;
  e.text = t;
  return e;
}
Expr unary(char op, ExprId c) {
  Expr e;
  e.kind = ExprKind::Unary;
  e.op = op;
  e.children = {c};
  return e;
}
Expr binary(char op, ExprId l, ExprId r) {
  Expr e;
  e.kind = ExprKind::Binary;
  e.op = op;
  e.children = {l, r};
  return e;
}

struct Lcg {
  std::uint64_t s;
  std::uint32_t next(std::uint32_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  }
};

// Random source text from the expression grammar, with random spacing, redundant parentheses and
// varied number spellings.
std::string gen(Lcg& g, int depth);

std::string gen_number(Lcg& g) {
  static const char* const nums[] = {"0",    "8",      "8.0",   "8.000", "0.5",   "10mm", "30deg",
                                     "1e5",  "1E-3",   "0.0001", "1e-7", "2.5e+3", "1e15", "3em",
                                     "007",  "1e300",  "0.1",   "123.456in", "999999999999999.9"};
  return nums[g.next(sizeof(nums) / sizeof(nums[0]))];
}

std::string sp(Lcg& g) {
  switch (g.next(4)) {
    case 0: return " ";
    case 1: return "  ";
    default: return "";
  }
}

std::string gen_primary(Lcg& g, int depth) {
  const std::uint32_t k = depth <= 0 ? g.next(4) : g.next(9);
  switch (k) {
    case 0: return gen_number(g);
    case 1: {
      static const char* const strs[] = {"\"x\"", "\"M5x0.8\"", "\"a\\\"b\"", "\"tab\\tnl\\n\\\\\"", "\"\""};
      return strs[g.next(5)];
    }
    case 2: return "top";
    case 3: return "cable_slot.floor";
    case 4: return "mount[" + gen(g, depth - 1) + "].bore";
    case 5: {
      std::string s = "rect(" + sp(g);
      const std::uint32_t n = g.next(4);
      for (std::uint32_t i = 0; i < n; ++i) {
        if (i > 0) s += "," + sp(g) + (g.next(3) == 0 ? "\n" : "");
        if (g.next(2) == 0) s += "size" + sp(g) + ":" + sp(g);
        s += gen(g, depth - 1);
      }
      return s + sp(g) + ")";
    }
    case 6: return "(" + sp(g) + gen(g, depth - 1) + sp(g) + "," + sp(g) + gen(g, depth - 1) + ")";
    case 7: return "(" + sp(g) + gen(g, depth - 1) + sp(g) + ")";
    default: return "((" + gen(g, depth - 1) + "))";
  }
}

std::string gen_unary(Lcg& g, int depth) {
  switch (g.next(5)) {
    case 0: return "-" + sp(g) + gen_primary(g, depth);
    case 1: return "+" + gen_primary(g, depth);
    default: return gen_primary(g, depth);
  }
}

std::string gen(Lcg& g, int depth) {
  std::string s = gen_unary(g, depth);
  const std::uint32_t n = depth <= 0 ? 0 : g.next(4);
  static const char ops[] = {'+', '-', '*', '/'};
  for (std::uint32_t i = 0; i < n; ++i) {
    s += sp(g);
    s += ops[g.next(4)];
    s += sp(g);
    s += gen_unary(g, depth - 1);
  }
  return s;
}

}  // namespace

CAD_TEST(numbers_have_one_spelling) {
  CAD_CHECK(fmt("8") == "8");
  CAD_CHECK(fmt("8.0") == "8");
  CAD_CHECK(fmt("8.000") == "8");
  CAD_CHECK(fmt("007") == "7");
  CAD_CHECK(fmt("0") == "0");
  CAD_CHECK(fmt("0.0deg") == "0deg");
  CAD_CHECK(fmt("0.50mm") == "0.5mm");
  CAD_CHECK(fmt("0.1") == "0.1");
  CAD_CHECK(fmt("123.456in") == "123.456in");
  CAD_CHECK(fmt("1e5") == "100000");
  CAD_CHECK(fmt("2.5e+3") == "2500");
  CAD_CHECK(fmt("1E-3") == "0.001");
  CAD_CHECK(fmt("0.0001") == "0.0001");      // not 1e-04
  CAD_CHECK(fmt("30deg") == "30deg");
  CAD_CHECK(fmt("3em") == "3em");            // a unit starting with e
}

CAD_TEST(number_rule_boundaries) {
  CAD_CHECK(fmt("0.000001") == "0.000001");  // 1e-6: fixed
  CAD_CHECK(fmt("0.00000099") == "9.9e-07"); // below 1e-6: scientific
  CAD_CHECK(fmt("1e-7") == "1e-07");
  CAD_CHECK(fmt("1e-7mm") == "1e-07mm");
  CAD_CHECK(fmt("999999999999999.9") == "999999999999999.9");  // below 1e15: fixed
  CAD_CHECK(fmt("1e15") == "1e+15");          // 1e15: scientific
  CAD_CHECK(fmt("1500000000000000") == "1.5e+15");
  // 16 significant digits at 1e15: scientific, not the 16-digit fixed form.
  CAD_CHECK(fmt("1234567890123456") == "1.234567890123456e+15");
  CAD_CHECK(fmt("1e300") == "1e+300");
  CAD_CHECK(fmt("1.7976931348623157e308") == "1.7976931348623157e+308");
  CAD_CHECK(fmt("5e-324") == "5e-324");
  CAD_CHECK(fmt("0.30000000000000004") == "0.30000000000000004");
}

CAD_TEST(strings_are_escaped) {
  CAD_CHECK(fmt("\"cable_slot\"") == "\"cable_slot\"");
  CAD_CHECK(fmt("\"\"") == "\"\"");
  CAD_CHECK(fmt("\"a\\\"b\"") == "\"a\\\"b\"");
  CAD_CHECK(fmt("\"back\\\\slash\"") == "\"back\\\\slash\"");
  CAD_CHECK(fmt("\"l1\\nl2\"") == "\"l1\\nl2\"");
  CAD_CHECK(fmt("\"a\\tb\"") == "\"a\\tb\"");
  CAD_CHECK(fmt("\"raw\ttab\"") == "\"raw\\ttab\"");  // a raw tab is written as \t
  CAD_CHECK(fmt("\"caf\xc3\xa9 #1\"") == "\"caf\xc3\xa9 #1\"");  // other bytes unchanged
}

CAD_TEST(paths_calls_and_tuples) {
  CAD_CHECK(fmt("top") == "top");
  CAD_CHECK(fmt("cable_slot . floor") == "cable_slot.floor");
  CAD_CHECK(fmt("mount[ 3 ].bore") == "mount[3].bore");
  CAD_CHECK(fmt("a[1][2].b.c[i+1]") == "a[1][2].b.c[i + 1]");
  CAD_CHECK(fmt("f()") == "f()");
  CAD_CHECK(fmt("f( )") == "f()");
  CAD_CHECK(fmt("block(100,60 ,  20)") == "block(100, 60, 20)");
  CAD_CHECK(fmt("rect( center : ( 50 ,30 ), size:(40,12) )") ==
            "rect(center: (50, 30), size: (40, 12))");
  CAD_CHECK(fmt("grid(origin: (10, 10),\n     pitch: (80, 40),\n     count: (2, 2))") ==
            "grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))");
  CAD_CHECK(fmt("m[2](3)") == "m[2](3)");
  CAD_CHECK(fmt("(1,2,3)") == "(1, 2, 3)");
  CAD_CHECK(fmt("( (1), ((2)) )") == "(1, 2)");
  CAD_CHECK(fmt("((x))") == "x");
  CAD_CHECK(fmt("(\n1,\n2\n)") == "(1, 2)");
}

CAD_TEST(unary_operators) {
  CAD_CHECK(fmt("-3") == "-3");
  CAD_CHECK(fmt("+Z") == "+Z");
  CAD_CHECK(fmt("- 3") == "-3");
  CAD_CHECK(fmt("-f(x)") == "-f(x)");
  CAD_CHECK(fmt("-(3)") == "-3");
  CAD_CHECK(fmt("-(a + b)") == "-(a + b)");
  CAD_CHECK(fmt("-(a*b)") == "-(a * b)");
  CAD_CHECK(fmt("-(-x)") == "-(-x)");
  CAD_CHECK(fmt("+(-x)") == "+(-x)");
  CAD_CHECK(fmt("-a*b") == "-a * b");
  CAD_CHECK(fmt("a - -b") == "a - -b");
  CAD_CHECK(fmt("a*-b") == "a * -b");
  CAD_CHECK(fmt("-(1, 2)") == "-(1, 2)");  // a Tuple operand prints its own parentheses
}

CAD_TEST(binary_parentheses_only_where_needed) {
  CAD_CHECK(fmt("1+2") == "1 + 2");
  CAD_CHECK(fmt("a+b+c") == "a + b + c");
  CAD_CHECK(fmt("(a+b)+c") == "a + b + c");
  CAD_CHECK(fmt("a+(b+c)") == "a + (b + c)");
  CAD_CHECK(fmt("a-(b-c)") == "a - (b - c)");
  CAD_CHECK(fmt("(a-b)-c") == "a - b - c");
  CAD_CHECK(fmt("a-(b+c)") == "a - (b + c)");
  CAD_CHECK(fmt("a+b*c") == "a + b * c");
  CAD_CHECK(fmt("a+(b*c)") == "a + b * c");
  CAD_CHECK(fmt("(a+b)*c") == "(a + b) * c");
  CAD_CHECK(fmt("a*(b+c)") == "a * (b + c)");
  CAD_CHECK(fmt("a*b/c") == "a * b / c");
  CAD_CHECK(fmt("a*(b/c)") == "a * (b / c)");
  CAD_CHECK(fmt("a/(b*c)") == "a / (b * c)");
  CAD_CHECK(fmt("(a*b)+(c/d)") == "a * b + c / d");
  CAD_CHECK(fmt("(a-b)/(c-d)") == "(a - b) / (c - d)");
  CAD_CHECK(fmt("((a))*((b))") == "a * b");
  CAD_CHECK(fmt("f((a+b)*2, k: -(c-d))") == "f((a + b) * 2, k: -(c - d))");
  CAD_CHECK(fmt("x[(i+1)*2]") == "x[(i + 1) * 2]");
}

CAD_TEST(hand_built_trees) {
  // Trees with Unary under Unary and Binary under Unary: the rule adds the parentheses.
  std::vector<Expr> v;
  const ExprId x = add(v, name("x"));
  const ExprId nx = add(v, unary('-', x));
  const ExprId nnx = add(v, unary('-', nx));
  CAD_CHECK(format_expr(v, nnx) == "-(-x)");
  const ExprId y = add(v, name("y"));
  const ExprId sum = add(v, binary('+', x, y));
  const ExprId prod = add(v, binary('*', sum, nx));
  CAD_CHECK(format_expr(v, prod) == "(x + y) * -x");
  const ExprId div = add(v, binary('/', nx, prod));
  CAD_CHECK(format_expr(v, div) == "-x / ((x + y) * -x)");
  // Only root's subtree is read: x alone.
  CAD_CHECK(format_expr(v, x) == "x");
}

CAD_TEST(round_trip_on_random_expressions) {
  Lcg g{26};
  int parsed = 0;
  int bad = 0;
  for (int iter = 0; iter < 20000; ++iter) {
    const std::string src = gen(g, 1 + static_cast<int>(g.next(4)));
    const Parsed a = parse(src);
    if (!a.ok || !a.consumed_all) continue;  // the generator can produce e.g. "- -3"
    ++parsed;
    const std::string once = format_expr(a.nodes, a.root);
    const Parsed b = parse(once);
    if (!b.ok || !b.consumed_all) {
      ++bad;
      continue;
    }
    bad += (to_sexpr(b.nodes, b.root) == to_sexpr(a.nodes, a.root)) ? 0 : 1;  // same tree
    bad += (format_expr(b.nodes, b.root) == once) ? 0 : 1;                    // idempotent
    bad += (once.find('\n') == std::string::npos) ? 0 : 1;                    // one line
  }
  CAD_CHECK(parsed > 10000);
  CAD_CHECK(bad == 0);
}
