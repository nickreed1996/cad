// format_comment_rule_a_test.cpp — acceptance tests for T-047: rule 1a of the comment placement in
// format_file (cad/lang/format.hpp) skips a statement when another statement starts between its end
// and the comment, so a comment inside a later statement's header goes to that statement.
//
// - the cases that change: a comment in a later statement's multi-line argument, after a later
//   statement's '{', after a later statement on the same line;
// - the cases that must not change (rule 1a as before);
// - random lines of `;`-separated statements with a comment inside the last one's argument.
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <vector>

using namespace cad::lang;

namespace {

std::string fmt(const std::string& src) {
  const std::vector<Token> tokens = tokenize(src);
  SyntaxTree tree;
  std::vector<Diagnostic> diags;
  if (!parse_file(tokens, tree, diags)) return "<parse error>";
  return format_file(tree);
}

struct Lcg {
  std::uint64_t s;
  std::uint32_t next(std::uint32_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  }
};

}  // namespace

CAD_TEST(comment_inside_a_later_statements_header) {
  // The case found with cad fmt: setup top ends before the comment, but profile starts after it and
  // holds the comment in its argument.
  CAD_CHECK(fmt("op p { setup top; profile rect(1, # centre\n 2) }") ==
            "op p {\n  setup top\n  profile rect(1, 2)  # centre\n}\n");
  CAD_CHECK(fmt("p {\n  a; b f(1, # c\n 2)\n}") == "p {\n  a\n  b f(1, 2)  # c\n}\n");
  CAD_CHECK(fmt("p {\n  a {}; b f(1, # c\n 2)\n}") == "p {\n  a {}\n  b f(1, 2)  # c\n}\n");
  // After a later statement's '{'.
  CAD_CHECK(fmt("p {\n  x; y { # c\n    z\n  }\n}") == "p {\n  x\n  y {  # c\n    z\n  }\n}\n");
  // The grammar-style example in full.
  CAD_CHECK(fmt("op pocket \"cable_slot\" { setup top; profile rect(center: (50, 30),   # centre\n"
                "    size: (40, 12)); depth 8 }") ==
            "op pocket \"cable_slot\" {\n  setup top\n"
            "  profile rect(center: (50, 30), size: (40, 12))  # centre\n  depth 8\n}\n");
}

CAD_TEST(unchanged_cases) {
  CAD_CHECK(fmt("depth 8 # deep") == "depth 8  # deep\n");
  CAD_CHECK(fmt("a { b } # c") == "a {\n  b\n}  # c\n");
  CAD_CHECK(fmt("a { b { c } } # x") == "a {\n  b {\n    c\n  }\n}  # x\n");
  CAD_CHECK(fmt("p {\n  a; b # c\n}") == "p {\n  a\n  b  # c\n}\n");
  CAD_CHECK(fmt("a { b 1 # c\n}") == "a {\n  b 1  # c\n}\n");
  // A statement that ends on the line, followed by a complete statement, then the comment: the later
  // statement ends last and takes it (it starts after the first one ends, so the first is skipped;
  // nothing starts after the second).
  CAD_CHECK(fmt("p {\n  a; b; c # x\n}") == "p {\n  a\n  b\n  c  # x\n}\n");
  // A block closing on the comment's line with its children: the outer one still takes it.
  CAD_CHECK(fmt("p {\n  q { r; s } # x\n}") == "p {\n  q {\n    r\n    s\n  }  # x\n}\n");
}

CAD_TEST(random_lines_with_a_comment_in_the_last_statement) {
  // k statements on one line separated by ';', the last one with a multi-line call argument holding
  // the comment: the comment always trails the last statement.
  Lcg g{47};
  static const char* const kws[] = {"op", "setup", "depth", "units", "x"};
  int bad = 0;
  for (int iter = 0; iter < 500; ++iter) {
    const std::uint32_t k = 1 + g.next(4);
    std::string src = "p {\n  ";
    std::string want = "p {\n";
    for (std::uint32_t i = 0; i + 1 < k; ++i) {
      const std::string kw = kws[g.next(5)];
      const bool block = g.next(3) == 0;
      src += kw + (block ? " {}" : "") + "; ";
      want += "  " + kw + (block ? " {}" : "") + "\n";
    }
    const std::string last = kws[g.next(5)];
    src += last + " f(1, # m" + std::to_string(iter) + "\n    2)\n}\n";
    want += "  " + last + " f(1, 2)  # m" + std::to_string(iter) + "\n}\n";
    bad += fmt(src) == want ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
}
