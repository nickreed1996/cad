// format_test.cpp — acceptance tests for T-031: format_file in cad/lang/format.hpp (statements,
// blocks, blank lines; comments are T-032's).
//
// - exact output for the task's examples, the grammar's example and layout edge cases;
// - the blank-line rule: kept as exactly one, never at the start or end of a block;
// - round trip on random files: format, parse again, same statements and expressions; formatting
//   is idempotent; the output has no ';', no trailing spaces, one final newline.
#include "cad/lang/ast.hpp"
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

using namespace cad::lang;

namespace {

struct Parsed {
  bool ok = false;
  SyntaxTree tree;
};

Parsed parse(const std::string& src) {
  Parsed p;
  const std::vector<Token> tokens = tokenize(src);
  std::vector<Diagnostic> diags;
  p.ok = parse_file(tokens, p.tree, diags);
  return p;
}

// Formats src, or "<parse error>".
std::string fmt(const std::string& src) {
  const Parsed p = parse(src);
  if (!p.ok) return "<parse error>";
  return format_file(p.tree);
}

// A structural fingerprint of a tree, independent of positions: keyword, argument S-expressions and
// block shape, pre-order.
void shape(const SyntaxTree& t, StmtId id, std::string& out) {
  const Statement& s = t.statements[id];
  out += "(" + s.keyword;
  for (const ExprId a : s.args) out += " " + to_sexpr(t.exprs, a);
  if (s.has_block) {
    out += " {";
    for (const StmtId c : s.body) shape(t, c, out);
    out += "}";
  }
  out += ")";
}
std::string shape(const SyntaxTree& t) {
  std::string out;
  shape(t, t.root, out);
  return out;
}

struct Lcg {
  std::uint64_t s;
  std::uint32_t next(std::uint32_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  }
};

std::string gen_sep(Lcg& g) {
  switch (g.next(6)) {
    case 0: return ";";
    case 1: return " ; ";
    case 2: return "\n\n";
    case 3: return "\n\n\n\n";
    case 4: return ";\n";
    default: return "\n";
  }
}

std::string gen_arg(Lcg& g) {
  static const char* const args[] = {"8",     "0.50mm", "top",    "\"M5x0.8\"", "+Z",
                                     "-3",    "a.b[2]", "f( 1 ,2 )", "rect(center: (50, 30))",
                                     "1+2*3", "(x)",    "( 1,\n 2 )", "8.000"};
  return args[g.next(sizeof(args) / sizeof(args[0]))];
}

std::string gen_stmt(Lcg& g, int depth) {
  static const char* const kws[] = {"op", "setup", "depth", "units", "pocket", "x"};
  std::string s = kws[g.next(6)];
  const std::uint32_t n = g.next(4);
  for (std::uint32_t i = 0; i < n; ++i) s += (g.next(2) == 0 ? " " : "   ") + gen_arg(g);
  if (depth > 0 && g.next(3) == 0) {
    s += g.next(2) == 0 ? "{" : " { ";
    const std::uint32_t k = g.next(4);
    if (g.next(2) == 0) s += gen_sep(g);
    for (std::uint32_t i = 0; i < k; ++i) {
      if (i > 0) s += gen_sep(g);
      s += (g.next(2) == 0 ? "" : "  ") + gen_stmt(g, depth - 1);
    }
    if (g.next(2) == 0) s += gen_sep(g);
    s += "}";
  }
  return s;
}

bool has_trailing_space(const std::string& s) {
  for (std::size_t i = 0; i + 1 < s.size(); ++i) {
    if (s[i + 1] == '\n' && (s[i] == ' ' || s[i] == '\t')) return true;
  }
  return false;
}

}  // namespace

CAD_TEST(task_examples) {
  CAD_CHECK(fmt("part{a 1;b 2}") == "part {\n  a 1\n  b 2\n}\n");
  CAD_CHECK(fmt("part \"x\" {}") == "part \"x\" {}\n");
  CAD_CHECK(fmt("part { }") == "part {}\n");
  CAD_CHECK(fmt("part {\n\n}") == "part {}\n");
  CAD_CHECK(fmt("part {\n  a\n\n\n  b\n}") == "part {\n  a\n\n  b\n}\n");
  CAD_CHECK(fmt("part {\n\n  a\n}") == "part {\n  a\n}\n");
  CAD_CHECK(fmt("part {\n  stock block( 100,60 ,20 )\n}") == "part {\n  stock block(100, 60, 20)\n}\n");
}

CAD_TEST(single_statements) {
  CAD_CHECK(fmt("part") == "part\n");
  CAD_CHECK(fmt("\n\n  part   \"x\"  \n\n") == "part \"x\"\n");
  CAD_CHECK(fmt("part;") == "part\n");
  CAD_CHECK(fmt("depth 8.0 0.50mm 1e5") == "depth 8 0.5mm 100000\n");
  CAD_CHECK(fmt("p f(1,\n   2)") == "p f(1, 2)\n");
}

CAD_TEST(juxtaposed_arguments_stay_separate) {
  // Rule a: a later argument starting with + or - is wrapped, or it would join the previous one.
  CAD_CHECK(fmt("move (3) (-4)") == "move 3 (-4)\n");
  CAD_CHECK(fmt("move (3) (+4)") == "move 3 (+4)\n");
  CAD_CHECK(fmt("move -3 4") == "move -3 4\n");            // never the first argument
  CAD_CHECK(fmt("move 2.5 (-b * c)") == "move 2.5 (-b * c)\n");
  // Rule b: before an argument starting with (, a previous argument ending in a name or ] is
  // wrapped, or the ( would make it a call.
  CAD_CHECK(fmt("p (a) (1, 2)") == "p (a) (1, 2)\n");
  CAD_CHECK(fmt("p (a.b) (1, 2)") == "p (a.b) (1, 2)\n");
  CAD_CHECK(fmt("p (a[1]) (2, 3)") == "p (a[1]) (2, 3)\n");
  CAD_CHECK(fmt("p (x) ((a+b)*c)") == "p (x) (a + b) * c\n");
  CAD_CHECK(fmt("p (a + b) (1, 2)") == "p (a + b) (1, 2)\n");
  CAD_CHECK(fmt("move (a) (-4)") == "move (a) (-4)\n");    // a, then b
  CAD_CHECK(fmt("p (a) (b) (1, 2)") == "p (a) (b) (1, 2)\n");  // right to left cascade
  // Not after a Number (even with a unit), a String, ')' or a call; not before other starts.
  CAD_CHECK(fmt("p 8 (1, 2)") == "p 8 (1, 2)\n");
  CAD_CHECK(fmt("p 8mm (1, 2)") == "p 8mm (1, 2)\n");
  CAD_CHECK(fmt("p \"s\" (2, 3)") == "p \"s\" (2, 3)\n");
  CAD_CHECK(fmt("p f(1) (2, 3)") == "p f(1) (2, 3)\n");
  CAD_CHECK(fmt("p (1, 2) (3, 4)") == "p (1, 2) (3, 4)\n");
  CAD_CHECK(fmt("p (a) b") == "p a b\n");
  CAD_CHECK(fmt("p (a) 3") == "p a 3\n");
  // Each form parses back to the same arguments.
  for (const char* src : {"move (3) (-4)", "p (a) (1, 2)", "p (x) ((a+b)*c)", "p 8 (1, 2)",
                          "move (a) (-4)", "p (a) (b) (1, 2)", "p (a[1]) (2, 3)"}) {
    const Parsed a = parse(src);
    const Parsed b = parse(fmt(src));
    CAD_CHECK(a.ok && b.ok && shape(a.tree) == shape(b.tree));
  }
}

CAD_TEST(the_grammar_example) {
  // The grammar's example without its comment is already canonical: it formats to itself.
  const std::string canonical =
      "part \"bracket\" {\n"
      "  units mm\n"
      "  material \"6061-T6\"\n"
      "  process mill_3axis {\n"
      "    stock block(100, 60, 20)\n"
      "  }\n"
      "\n"
      "  setup top {\n"
      "    access +Z\n"
      "  }\n"
      "\n"
      "  op pocket \"cable_slot\" {\n"
      "    setup top\n"
      "    profile rect(center: (50, 30), size: (40, 12))\n"
      "    depth 8\n"
      "    corner_radius 3\n"
      "  }\n"
      "}\n";
  CAD_CHECK(fmt(canonical) == canonical);
  // The original layout, with one-line blocks and the comment, formats to the same text (the
  // comment is dropped until T-032).
  const std::string original =
      "part \"bracket\" {\n"
      "  units mm\n"
      "  material \"6061-T6\"\n"
      "  process mill_3axis { stock block(100, 60, 20) }\n"
      "\n"
      "  setup top { access +Z }\n"
      "\n"
      "  op pocket \"cable_slot\" {\n"
      "    setup top\n"
      "    profile rect(center: (50, 30), size: (40, 12))\n"
      "    depth 8\n"
      "    corner_radius 3        # >= 6mm endmill radius\n"
      "  }\n"
      "}\n";
  CAD_CHECK(fmt(original) == canonical);
}

CAD_TEST(blank_lines_use_end_positions) {
  // The gap is measured from where the previous statement ends, not where it starts: a block that
  // closes on line 4 followed by a statement on line 5 has no blank line.
  CAD_CHECK(fmt("part {\n  a {\n    b\n  }\n  c\n}") == "part {\n  a {\n    b\n  }\n  c\n}\n");
  CAD_CHECK(fmt("part {\n  a {\n    b\n  }\n\n  c\n}") ==
            "part {\n  a {\n    b\n  }\n\n  c\n}\n");
  // A multi-line argument: "a f(1,\n2)" ends on line 3; "b" on line 4 is adjacent.
  CAD_CHECK(fmt("part {\n  a f(1,\n2)\n  b\n}") == "part {\n  a f(1, 2)\n  b\n}\n");
  CAD_CHECK(fmt("part {\n  a f(1,\n2)\n\n  b\n}") == "part {\n  a f(1, 2)\n\n  b\n}\n");
  // Statements on one line: no blank line between them.
  CAD_CHECK(fmt("part {\n  a; b; c\n}") == "part {\n  a\n  b\n  c\n}\n");
  // No blank line before '}' either.
  CAD_CHECK(fmt("part {\n  a\n\n\n}") == "part {\n  a\n}\n");
  // Nested blocks keep their own blank lines.
  CAD_CHECK(fmt("p {\n  q {\n    a\n\n    b\n  }\n}") == "p {\n  q {\n    a\n\n    b\n  }\n}\n");
}

CAD_TEST(deep_nesting_indents) {
  std::string src = "a";
  std::string want;
  for (int i = 0; i < 10; ++i) src += " { a";
  for (int i = 0; i < 10; ++i) src += " }";
  // a {\n  a {\n    a ... }
  for (int d = 0; d <= 10; ++d) want += std::string(static_cast<std::size_t>(2 * d), ' ') + "a" + (d < 10 ? " {\n" : "\n");
  for (int d = 9; d >= 0; --d) want += std::string(static_cast<std::size_t>(2 * d), ' ') + "}\n";
  CAD_CHECK(fmt(src) == want);
}

CAD_TEST(round_trip_on_random_files) {
  Lcg g{31};
  int bad = 0;
  int parsed = 0;
  for (int iter = 0; iter < 3000; ++iter) {
    const std::string src = "part " + std::string(g.next(2) == 0 ? "\"p\" " : "") + "{\n" +
                            gen_stmt(g, 2) + gen_sep(g) + gen_stmt(g, 3) + "\n}\n";
    const Parsed a = parse(src);
    if (!a.ok) continue;
    ++parsed;
    const std::string once = format_file(a.tree);
    const Parsed b = parse(once);
    if (!b.ok) {
      ++bad;
      continue;
    }
    bad += shape(b.tree) == shape(a.tree) ? 0 : 1;            // same meaning
    bad += format_file(b.tree) == once ? 0 : 1;               // idempotent
    bad += once.find(';') == std::string::npos ? 0 : 1;            // ';' never written
    bad += has_trailing_space(once) ? 1 : 0;
    bad += (!once.empty() && once.back() == '\n' &&
            (once.size() < 2 || once[once.size() - 2] != '\n'))
               ? 0
               : 1;                                            // exactly one final newline
    bad += once.find("{\n\n") == std::string::npos ? 0 : 1;   // no blank line after '{'
    bad += once.find("\n\n\n") == std::string::npos ? 0 : 1;  // never two blank lines
  }
  CAD_CHECK(parsed > 2500);
  CAD_CHECK(bad == 0);
}
