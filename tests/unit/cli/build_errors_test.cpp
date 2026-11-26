// build_errors_test.cpp — acceptance tests for T-144: build_message and build_error_line in
// cad/cli/build_errors.hpp.
//
// Each case is a small part file that fails to build in one way; the test builds it with build_part
// and checks the whole error line: the file name, the line and column (of the expression when the
// error names one, else of the statement; for an op's failure, of what the runner names, else the op),
// and the message (a stage word and the error_name words, the op's name as written, the instance of a
// patterned op).
#include "cad/cli/build_errors.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

// The error line for src, or "PARSE" if it does not parse, or "BUILT" if it builds.
std::string line_for(std::string_view src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d) || tree.statements.empty()) return "PARSE";
  const m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  if (r.error == m::BuildError::none) return "BUILT";
  return cad::cli::build_error_line(tree, r, "p.part");
}

// A file with a stock, setup `top` and a face mill; `rest` is added before the closing brace.
std::string part(std::string_view rest, std::string_view stock = "block(100, 60, 20)") {
  return std::string("part \"p\" {\n"                      // 1
                     "  units mm\n"                        // 2
                     "  process mill_3axis { stock ") +    // 3
         std::string(stock) +
         " }\n"
         "  setup top { access +Z }\n"                     // 4
         "  op face_mill \"top_face\" {\n"                 // 5
         "    setup top\n"                                 // 6
         "    depth 1\n"                                   // 7
         "  }\n" +                                         // 8
         std::string(rest) + "}\n";
}

}  // namespace

CAD_TEST(file_level) {
  CAD_CHECK(line_for("part \"p\" {\n  setup top { access +Z }\n}\n") == "p.part:1:1: error: units: missing\n");
  CAD_CHECK(line_for("part \"p\" {\n  units mm\n  param w = 2 * q\n}\n") == "p.part:3:17: error: param: eval\n");
  CAD_CHECK(line_for("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 0, 20) }\n}\n") ==
            "p.part:3:41: error: process: not_positive\n");
  CAD_CHECK(line_for("part \"p\" {\n  units mm\n}\n") ==
            "p.part:1:1: error: no process: the part needs `process mill_3axis { stock block(x, y, z) }`, or an "
            "`op extrude` or `op revolve` as its first op\n");
  CAD_CHECK(line_for("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                     "  setup Top { access +Z }\n}\n") == "p.part:4:3: error: setup: bad_name\n");
  CAD_CHECK(line_for(part("  op pocket \"top_face\" {\n  }\n")) == "p.part:9:3: error: op: duplicate\n");
  CAD_CHECK(line_for(part("  op sweep \"e\" {\n  }\n")) == "p.part:9:3: error: op sweep cannot be built yet\n");
  CAD_CHECK(line_for(part("", "block(100, 60, 0.000001)")) == "p.part:3:3: error: stock: too_thin\n");
  CAD_CHECK(line_for(part("")) == "BUILT");
}

CAD_TEST(op_level) {
  // The runner's statement and expression.
  CAD_CHECK(line_for(part("  op face_mill \"a\" {\n    setup side\n    depth 1\n  }\n")) ==
            "p.part:10:5: error: op \"a\": setup: unknown_setup\n");
  CAD_CHECK(line_for(part("  op face_mill \"a\" {\n    setup top\n    depth 5deg\n  }\n")) ==
            "p.part:11:11: error: op \"a\": argument: not_length\n");
  CAD_CHECK(line_for(part("  op pocket \"a\" {\n    setup top\n"
                          "    profile ellipse(center: (50, 30), size: (40, 12))\n    depth 8\n  }\n")) ==
            "p.part:11:13: error: op \"a\": profile: unknown_shape\n");
  CAD_CHECK(line_for(part("  op hole \"m[1..4]\" {\n    setup top\n    type tapped \"M5x0.7\"\n    depth 10\n  }\n")) ==
            "p.part:11:17: error: op \"m[1..4]\": hole_type: unknown_thread\n");
  // A missing statement: the op itself.
  CAD_CHECK(line_for(part("  op hole \"m[1..4]\" {\n    setup top\n    type drilled\n    diameter 5\n"
                          "    depth 10\n  }\n")) == "p.part:9:3: error: op \"m[1..4]\": pattern: missing\n");
  CAD_CHECK(line_for(part("  op hole \"m[1..3]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n")) ==
            "p.part:14:5: error: op \"m[1..3]\": count\n");
  // The op failed: the detail word is from the op kind's own enum.
  CAD_CHECK(line_for(part("  op face_mill \"again\" {\n    setup top\n    depth 30\n  }\n")) ==
            "p.part:9:3: error: op \"again\": op: too_deep\n");
  CAD_CHECK(line_for(part("  op pocket \"deep\" {\n    setup top\n"
                          "    profile rect(center: (50, 30), size: (40, 12))\n    depth 25\n  }\n")) ==
            "p.part:9:3: error: op \"deep\": op: too_deep\n");
  CAD_CHECK(line_for(part("  op pocket \"edge\" {\n    setup top\n"
                          "    profile rect(center: (5, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n  }\n")) ==
            "p.part:9:3: error: op \"edge\": recess: placement\n");
  // A patterned op: the instance that failed.
  CAD_CHECK(line_for(part("  op hole \"q[5..6]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (95, 40), count: (2, 1))\n  }\n")) ==
            "p.part:9:3: error: op \"q[5..6]\": recess: no_face (instance 6)\n");
}

CAD_TEST(messages) {
  // build_message is the text after "error: "; other fields of the result are not looked at.
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(part("  op sweep \"s\" {\n  }\n")), tree, d));
  m::BuildResult r;
  r.error = m::BuildError::units;
  r.units = m::UnitsError::not_length;
  CAD_CHECK(cad::cli::build_message(tree, r) == "units: not_length");
  r = m::BuildResult{};
  r.error = m::BuildError::op;
  r.stmt = tree.statements[tree.root].body.back();
  r.run.error = m::RunError::names;
  r.run.carry = cad::naming::CarryError::no_role;
  CAD_CHECK(cad::cli::build_message(tree, r) == "op \"s\": names: no_role");
  // An op failure of a kind without its own enum names no detail.
  r.run = m::RunResult{};
  r.run.error = m::RunError::op;
  r.run.op_error = 3;
  CAD_CHECK(cad::cli::build_message(tree, r) == "op \"s\": op");
  // A value past the enum's end is "unknown", not a crash.
  r = m::BuildResult{};
  r.error = m::BuildError::op;
  r.stmt = tree.statements[tree.root].body.back();
  r.run.error = m::RunError::recess;
  r.run.op_error = 200;
  CAD_CHECK(cad::cli::build_message(tree, r) == "op \"s\": recess: unknown");
  r = m::BuildResult{};
  CAD_CHECK(cad::cli::build_message(tree, r) == "build: none");
}
