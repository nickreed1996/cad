// format_comments_test.cpp — acceptance tests for T-032: comments in format_file
// (cad/lang/format.hpp).
//
// - exact output for each placement rule: after a statement's end, inside a header, on its own
//   line in a block or at the top level; several trailing comments on one output line; blank lines
//   around comments; trailing whitespace stripped from comment text;
// - the grammar's example with comments added everywhere;
// - random files with comments: every comment kept, in source order, the statements unchanged, and
//   formatting idempotent.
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

std::string fmt(const std::string& src) {
  const Parsed p = parse(src);
  if (!p.ok) return "<parse error>";
  return format_file(p.tree);
}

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

// The comment texts of a tree in order, trailing whitespace removed.
std::vector<std::string> comment_texts(const SyntaxTree& t) {
  std::vector<std::string> v;
  for (const CommentRecord& c : t.comments) {
    std::string s = c.text;
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) s.pop_back();
    v.push_back(s);
  }
  return v;
}

struct Lcg {
  std::uint64_t s;
  std::uint32_t next(std::uint32_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  }
};

int g_comment_id = 0;
std::string comment() { return "# c" + std::to_string(g_comment_id++); }

std::string gen_sep(Lcg& g) {
  switch (g.next(7)) {
    case 0: return ";";
    case 1: return "\n\n";
    case 2: return "  " + comment() + "\n";
    case 3: return "\n" + comment() + "\n";
    case 4: return "\n\n  " + comment() + "\n\n";
    case 5: return " " + comment() + "\n  " + comment() + "\n";
    default: return "\n";
  }
}

std::string gen_arg(Lcg& g) {
  switch (g.next(8)) {
    case 0: return "8";
    case 1: return "top";
    case 2: return "\"M5x0.8\"";
    case 3: return "f(1,  " + comment() + "\n   2)";
    case 4: return "rect(center: (50, 30),\n  " + comment() + "\n  size: (4, 2))";
    case 5: return "(1,\n 2)";
    case 6: return "-3";
    default: return "a.b";
  }
}

std::string gen_stmt(Lcg& g, int depth) {
  static const char* const kws[] = {"op", "setup", "depth", "units", "x"};
  std::string s = kws[g.next(5)];
  const std::uint32_t n = g.next(3);
  for (std::uint32_t i = 0; i < n; ++i) s += " " + gen_arg(g);
  if (depth > 0 && g.next(3) == 0) {
    s += " {";
    if (g.next(3) == 0) s += " " + comment();
    s += "\n";
    const std::uint32_t k = g.next(4);
    for (std::uint32_t i = 0; i < k; ++i) {
      if (i > 0) s += gen_sep(g);
      s += gen_stmt(g, depth - 1);
    }
    s += g.next(2) == 0 ? "\n" : gen_sep(g);
    if (g.next(4) == 0) s += comment() + "\n";
    s += "}";
  }
  return s;
}

}  // namespace

CAD_TEST(after_a_statement_end) {
  CAD_CHECK(fmt("depth 8 # deep") == "depth 8  # deep\n");
  CAD_CHECK(fmt("a {} # c") == "a {}  # c\n");
  // After the '}' of a block written on one line: the comment follows the printed '}'.
  CAD_CHECK(fmt("a { b } # c") == "a {\n  b\n}  # c\n");
  // Several statements end on the line: the one ending last (the outer '}') takes it.
  CAD_CHECK(fmt("a { b { c } } # x") == "a {\n  b {\n    c\n  }\n}  # x\n");
  // a ; b # c: b ends last.
  CAD_CHECK(fmt("p {\n  a; b # c\n}") == "p {\n  a\n  b  # c\n}\n");
  // A child ending on its parent's '{' line.
  CAD_CHECK(fmt("a { b 1 # c\n}") == "a {\n  b 1  # c\n}\n");
}

CAD_TEST(inside_a_header) {
  // After '{' on the header line.
  CAD_CHECK(fmt("a { # opens\n  b\n}") == "a {  # opens\n  b\n}\n");
  // On a later line of a multi-line argument (no statement ends there).
  CAD_CHECK(fmt("p f(1, # one\n 2)") == "p f(1, 2)  # one\n");
  CAD_CHECK(fmt("p f(1,\n # own line inside brackets\n 2)") ==
            "p f(1, 2)  # own line inside brackets\n");
}

CAD_TEST(innermost_header_wins) {
  // The comment is inside both a's header (its '{' line) and b's (b's argument continues on the
  // next line): the statement that starts last, b, takes it.
  CAD_CHECK(fmt("a { b f(1, # c\n 2)\n}") == "a {\n  b f(1, 2)  # c\n}\n");
}

CAD_TEST(several_trailing_comments_on_one_line) {
  // All but the last go on their own lines just before the statement; the last trails.
  CAD_CHECK(fmt("p f(1, # one\n 2, # two\n 3) # three") ==
            "# one\n# two\np f(1, 2, 3)  # three\n");
  CAD_CHECK(fmt("part {\n  p f(1, # one\n   2) # two\n}") ==
            "part {\n  # one\n  p f(1, 2)  # two\n}\n");
}

CAD_TEST(own_line_comments) {
  CAD_CHECK(fmt("# top\npart") == "# top\npart\n");
  CAD_CHECK(fmt("part\n# after") == "part\n# after\n");
  CAD_CHECK(fmt("part {\n  # first\n  a\n  # between\n  b\n  # last\n}") ==
            "part {\n  # first\n  a\n  # between\n  b\n  # last\n}\n");
  // Indentation follows the block, not the source.
  CAD_CHECK(fmt("part {\n# flush left\n      a {\n# deep\nb\n}\n}") ==
            "part {\n  # flush left\n  a {\n    # deep\n    b\n  }\n}\n");
  CAD_CHECK(fmt("part {\n  a\n  # only after a\n}") == "part {\n  a\n  # only after a\n}\n");
  // A block with no statements but an own-line comment is printed open, so the comment is kept.
  CAD_CHECK(fmt("part {\n  # only a comment\n}") == "part {\n  # only a comment\n}\n");
  CAD_CHECK(fmt("part { a {\n# x\n} }") == "part {\n  a {\n    # x\n  }\n}\n");
  // A comment after '{' of a block with no statements trails the header, which prints as {}.
  CAD_CHECK(fmt("a { # c\n}") == "a {}  # c\n");
}

CAD_TEST(blank_lines_around_comments) {
  // Blank lines are measured between items, comments included; at most one.
  CAD_CHECK(fmt("# a\n\n\n# b\npart") == "# a\n\n# b\npart\n");
  CAD_CHECK(fmt("# header\n\npart") == "# header\n\npart\n");
  CAD_CHECK(fmt("part {\n  a\n\n  # group 2\n  b\n}") == "part {\n  a\n\n  # group 2\n  b\n}\n");
  CAD_CHECK(fmt("part {\n  a\n  # glued\n\n  b\n}") == "part {\n  a\n  # glued\n\n  b\n}\n");
  // A comment line between two statements is not a blank line.
  CAD_CHECK(fmt("part {\n  a\n  # c\n  b\n}") == "part {\n  a\n  # c\n  b\n}\n");
  // Moved trailing comments stay glued to their statement: the blank line comes before them.
  CAD_CHECK(fmt("part {\n  a\n\n  p f(1, # one\n   2) # two\n}") ==
            "part {\n  a\n\n  # one\n  p f(1, 2)  # two\n}\n");
}

CAD_TEST(comment_text_is_trimmed) {
  CAD_CHECK(fmt("depth 8 # x   \t") == "depth 8  # x\n");
  CAD_CHECK(fmt("part\r\n# crlf\r\n") == "part\n# crlf\n");
  CAD_CHECK(fmt("part #") == "part  #\n");
}

CAD_TEST(the_grammar_example_with_comments) {
  const std::string src =
      "# file header\n"
      "\n"
      "part \"bracket\" {   # the part\n"
      "  units mm\n"
      "  # material next\n"
      "  material \"6061-T6\"\n"
      "  process mill_3axis { stock block(100, 60, 20) }   # one-liner\n"
      "\n"
      "  setup top { access +Z }\n"
      "\n"
      "  op pocket \"cable_slot\" {\n"
      "    setup top\n"
      "    profile rect(center: (50, 30),   # centre\n"
      "                 size: (40, 12))     # size\n"
      "    depth 8\n"
      "    corner_radius 3        # >= 6mm endmill radius\n"
      "    # last in block\n"
      "  }\n"
      "} # end\n"
      "# trailer\n";
  const std::string want =
      "# file header\n"
      "\n"
      "part \"bracket\" {  # the part\n"
      "  units mm\n"
      "  # material next\n"
      "  material \"6061-T6\"\n"
      "  process mill_3axis {\n"
      "    stock block(100, 60, 20)\n"
      "  }  # one-liner\n"
      "\n"
      "  setup top {\n"
      "    access +Z\n"
      "  }\n"
      "\n"
      "  op pocket \"cable_slot\" {\n"
      "    setup top\n"
      "    # centre\n"
      "    profile rect(center: (50, 30), size: (40, 12))  # size\n"
      "    depth 8\n"
      "    corner_radius 3  # >= 6mm endmill radius\n"
      "    # last in block\n"
      "  }\n"
      "}  # end\n"
      "# trailer\n";
  CAD_CHECK(fmt(src) == want);
  CAD_CHECK(fmt(want) == want);
}

CAD_TEST(random_files_keep_every_comment) {
  Lcg g{32};
  int bad = 0;
  int parsed = 0;
  for (int iter = 0; iter < 3000; ++iter) {
    std::string src;
    if (g.next(2) == 0) src += comment() + "\n" + (g.next(2) == 0 ? "\n" : "");
    src += "part {" + std::string(g.next(2) == 0 ? " " + comment() : "") + "\n" + gen_stmt(g, 2) +
           gen_sep(g) + gen_stmt(g, 3) + "\n}" + (g.next(2) == 0 ? " " + comment() : "") + "\n";
    if (g.next(2) == 0) src += comment() + "\n";
    const Parsed a = parse(src);
    if (!a.ok) continue;
    ++parsed;
    const std::string once = format_file(a.tree);
    const Parsed b = parse(once);
    if (!b.ok) {
      ++bad;
      continue;
    }
    bad += shape(b.tree) == shape(a.tree) ? 0 : 1;                  // statements unchanged
    bad += comment_texts(b.tree) == comment_texts(a.tree) ? 0 : 1;  // every comment, in order
    bad += format_file(b.tree) == once ? 0 : 1;                     // idempotent
    bad += once.find("\n\n\n") == std::string::npos ? 0 : 1;
    bad += once.find(" \n") == std::string::npos ? 0 : 1;
    bad += !once.empty() && once.back() == '\n' && once.rfind("\n\n") != once.size() - 2 ? 0 : 1;
  }
  CAD_CHECK(parsed > 2500);
  CAD_CHECK(bad == 0);
}
