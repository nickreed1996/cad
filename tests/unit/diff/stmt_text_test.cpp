// stmt_text_test.cpp — acceptance tests for T-148: head_text and stmt_label in cad/diff/stmt_text.hpp.
//
// The head text is the canonical form of a statement's arguments and value (format_expr, one space
// between arguments, " = " before the value), without the keyword and without the block, so two
// files that mean the same thing give the same text: `8.000` is `8`, `2.0mm` is `2mm`, spacing inside
// calls and tuples is fixed. The label is the keyword followed by the head text (just the keyword when
// the head is empty).
#include "cad/diff/stmt_text.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace df = cad::diff;

namespace {

const char* kSrc =
    "part \"bracket\" {\n"                                            // 0
    "  units mm\n"                                                    // 1
    "  param wall = 2.0mm\n"                                          // 2
    "  param w = 2.0 * (wall + 1mm)\n"                                // 3
    "  tol = 0.010\n"                                                 // 4
    "  material \"6061-T6\"\n"                                        // 5
    "  setup top { access +Z }\n"                                     // 6, 7
    "  foo { }\n"                                                     // 8
    "  op pocket \"cable_slot\" {\n"                                  // 9
    "    depth 8.000\n"                                               // 10
    "    profile rect(center: (50,30), size:(40, 12))\n"              // 11
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"                                   // 12
    "    type tapped \"M5x0.8\"\n"                                    // 13
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))   # four\n"  // 14
    "  }\n"
    "}\n";

}  // namespace

CAD_TEST(head_and_label) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(kSrc), t, d));
  CAD_REQUIRE(t.statements.size() == 15u);
  const std::vector<std::string> heads = {"\"bracket\"",
                                          "mm",
                                          "wall = 2mm",
                                          "w = 2 * (wall + 1mm)",
                                          "= 0.01",
                                          "\"6061-T6\"",
                                          "top",
                                          "+Z",
                                          "",
                                          "pocket \"cable_slot\"",
                                          "8",
                                          "rect(center: (50, 30), size: (40, 12))",
                                          "hole \"mount[1..4]\"",
                                          "tapped \"M5x0.8\"",
                                          "grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))"};
  const std::vector<std::string> labels = {"part \"bracket\"",
                                           "units mm",
                                           "param wall = 2mm",
                                           "param w = 2 * (wall + 1mm)",
                                           "tol = 0.01",
                                           "material \"6061-T6\"",
                                           "setup top",
                                           "access +Z",
                                           "foo",
                                           "op pocket \"cable_slot\"",
                                           "depth 8",
                                           "profile rect(center: (50, 30), size: (40, 12))",
                                           "op hole \"mount[1..4]\"",
                                           "type tapped \"M5x0.8\"",
                                           "pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))"};
  for (l::StmtId s = 0; s < 15u; ++s) {
    CAD_CHECK(df::head_text(t, s) == heads[s]);
    CAD_CHECK(df::stmt_label(t, s) == labels[s]);
  }
}

CAD_TEST(layout_does_not_matter) {
  // The same statements written differently give the same texts; a real change does not.
  l::SyntaxTree a;
  l::SyntaxTree b;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize("part \"p\" {\n  depth 8\n  size (1, 2)\n  param x = a+b*c\n}\n"), a, d));
  CAD_REQUIRE(l::parse_file(l::tokenize("part   \"p\"{\n\n  depth   8.0   # eight\n  size(1,2.000)\n"
                                        "  param x=(a + (b * c))\n}\n"),
                            b, d));
  for (l::StmtId s = 0; s < 4u; ++s) CAD_CHECK(df::head_text(a, s) == df::head_text(b, s));
  CAD_CHECK(df::head_text(a, 3) == "x = a + b * c");
  l::SyntaxTree c;
  CAD_REQUIRE(l::parse_file(l::tokenize("part \"p\" {\n  depth 8.5\n  size (2, 1)\n  param x = (a + b) * c\n}\n"), c, d));
  for (l::StmtId s = 1; s < 4u; ++s) CAD_CHECK(df::head_text(a, s) != df::head_text(c, s));
}
