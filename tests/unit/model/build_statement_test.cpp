// build_statement_test.cpp — acceptance tests for T-227: build_part refuses an op block that holds
// a statement its kind does not take (BuildError::statement, cad/model/build.hpp), and the line
// `cad build` prints for it (cad/model/build_report.hpp).
//
// - a statement of another op kind, a typo, a statement with a block: the error, the op's index,
//   the statement, an empty state, and the printed line at the statement;
// - the first op with such a statement, and in it the first such statement;
// - order: after the errors of the part's own statements and after `unsupported`, before the stock
//   is made and before any op runs;
// - files that build as before: the bracket, `skip` in a hole op, the rename record `was`;
// - the names of all the BuildError enumerators.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/run_ops.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::BuildError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(std::string_view src) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d) || b.tree.statements.empty()) return b;
  b.parsed = true;
  b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

// The error line for src, or "PARSE" if it does not parse, or "BUILT" if it builds.
std::string line_for(std::string_view src) {
  const Built b = build(src);
  if (!b.parsed) return "PARSE";
  if (b.r.error == BuildError::none) return "BUILT";
  return m::build_error_line(b.tree, b.r, "p.part");
}

// A file with a stock, setup `top` and a face mill (op 0); `rest` is added before the closing brace,
// starting on line 9.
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

const char* kPocket = "  op pocket \"slot\" {\n"                                  // 9
                      "    setup top\n"                                           // 10
                      "    profile rect(center: (50, 30), size: (40, 12))\n"      // 11
                      "    depth 8\n";                                            // 12

// build_part fails with BuildError::statement at op `op`, at a statement on `line` with `keyword`,
// and nothing else is set: no state, no expression, no runner result.
bool refused(std::string_view src, std::size_t op, std::uint32_t line, std::string_view keyword) {
  const Built b = build(src);
  if (!b.parsed || b.r.error != BuildError::statement || b.r.op != op) return false;
  if (b.r.stmt == 0u || b.r.stmt >= b.tree.statements.size()) return false;
  const l::Statement& s = b.tree.statements[b.r.stmt];
  return s.line == line && s.keyword == keyword && b.r.expr == 0u && b.r.run.error == m::RunError::none &&
         b.r.state.names.empty() && b.r.state.body.faces.empty();
}

// True when error_name(E(i)) == want[i] for every i, and the names past the end are "unknown".
bool spelled(const std::vector<std::string_view>& want) {
  for (std::size_t i = 0; i < want.size(); ++i)
    if (m::error_name(static_cast<BuildError>(i)) != want[i]) return false;
  return m::error_name(static_cast<BuildError>(want.size())) == "unknown" &&
         m::error_name(static_cast<BuildError>(255)) == "unknown";
}

}  // namespace

CAD_TEST(a_statement_the_op_does_not_take) {
  // skip belongs to a hole op, not to a pocket.
  const std::string skip = part(std::string(kPocket) + "    skip [2]\n  }\n");
  CAD_CHECK(refused(skip, 1, 13, "skip"));
  CAD_CHECK(line_for(skip) == "p.part:13:5: error: unknown statement in this op: skip\n");
  // A typo next to the real statement: today it is ignored, and the part builds 8 deep.
  const std::string typo = part(std::string(kPocket) + "    dpeth 9\n  }\n");
  CAD_CHECK(refused(typo, 1, 13, "dpeth"));
  CAD_CHECK(line_for(typo) == "p.part:13:5: error: unknown statement in this op: dpeth\n");
  // In the first op, on one line, with a block, with a value.
  CAD_CHECK(line_for("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                     "  setup top { access +Z }\n  op face_mill \"f\" { setup top; depth 1; feed 300 }\n}\n") ==
            "p.part:5:42: error: unknown statement in this op: feed\n");
  CAD_CHECK(refused(part(std::string(kPocket) + "    notes { depth 2 }\n  }\n"), 1, 13, "notes"));
  CAD_CHECK(refused(part(std::string(kPocket) + "    Depth = 3\n  }\n"), 1, 13, "Depth"));
  // A hole op does not take a pocket's statements.
  CAD_CHECK(refused(part("  op hole \"h\" {\n    setup top\n    corner_radius 3\n    type drilled\n  }\n"), 1, 11,
                    "corner_radius"));
}

CAD_TEST(the_first_one) {
  // Two in one op: the first in file order.
  CAD_CHECK(refused(part(std::string(kPocket) + "    zzz 1\n    aaa 2\n  }\n"), 1, 13, "zzz"));
  CAD_CHECK(refused(part("  op pocket \"slot\" {\n    bbb\n    setup top\n    aaa\n  }\n"), 1, 10, "bbb"));
  // Two ops: the first op in file order, whatever else is wrong later.
  const std::string two = part(std::string(kPocket) + "    skip [2]\n  }\n"            // 13, 14
                               "  op hole \"h\" {\n    setup top\n    bogus\n  }\n");   // 15 .. 18
  CAD_CHECK(refused(two, 1, 13, "skip"));
  const std::string later = part(std::string(kPocket) + "  }\n"                        // 13
                                 "  op hole \"h\" {\n    setup top\n    bogus\n  }\n"); // 14 .. 17
  CAD_CHECK(refused(later, 2, 16, "bogus"));
  // In the very first op.
  CAD_CHECK(refused("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                    "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    profile rect()\n    depth 1\n  }\n}\n",
                    0, 7, "profile"));
}

CAD_TEST(order_of_the_build_errors) {
  const std::string bad = std::string(kPocket) + "    skip [2]\n  }\n";
  // The part's own statements come first: units, setups, the op list.
  CAD_CHECK(line_for("part \"p\" {\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" + bad +
                     "}\n") == "p.part:1:1: error: units: missing\n");
  CAD_CHECK(line_for(part(bad + "  op pocket \"slot\" {\n  }\n")) == "p.part:15:3: error: op: duplicate\n");
  // An op kind that cannot be built yet is reported first, even when it comes later in the file.
  CAD_CHECK(line_for(part(bad + "  op extrude \"e\" {\n    whatever 1\n  }\n")) ==
            "p.part:15:3: error: op extrude cannot be built yet\n");
  // ... and its own statements are never called unknown.
  CAD_CHECK(line_for(part("  op extrude \"e\" {\n    whatever 1\n  }\n")) ==
            "p.part:9:3: error: op extrude cannot be built yet\n");
  // Before the stock is made: a stock that cannot be made is reported after it.
  CAD_CHECK(line_for(part(bad, "block(100, 60, 0.000001)")) == "p.part:13:5: error: unknown statement in this op: skip\n");
  CAD_CHECK(line_for(part("", "block(100, 60, 0.000001)")) == "p.part:3:3: error: stock: too_thin\n");
  // Before any op runs: an earlier op that would fail is not reached.
  const std::string deep = "  op face_mill \"again\" {\n    setup top\n    depth 30\n  }\n";   // 9 .. 12
  CAD_CHECK(line_for(part(deep)).find("error: op \"again\": op") != std::string::npos);
  CAD_CHECK(line_for(part(deep + "  op pocket \"slot\" {\n    setup top\n    bogus\n  }\n")) ==
            "p.part:15:5: error: unknown statement in this op: bogus\n");
  // A statement the op takes but in a bad form is still the runner's to report.
  CAD_CHECK(line_for(part("  op face_mill \"a\" {\n    setup top\n    depth 1\n    depth 2\n  }\n")).find("duplicate") !=
            std::string::npos);
}

CAD_TEST(files_that_build_as_before) {
  CAD_CHECK(line_for(part("")) == "BUILT");
  CAD_CHECK(line_for(part(std::string(kPocket) + "    corner_radius 3\n  }\n"
                          "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n")) == "BUILT");
  // skip is a hole op's statement.
  CAD_CHECK(line_for(part("  op hole \"m[1..4]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n    skip [2]\n  }\n")) ==
            "BUILT");
  // The rename record `cad mv` writes is taken by every op.
  CAD_CHECK(line_for(part(std::string(kPocket) + "    was \"cable_slot\"\n  }\n")) == "BUILT");
  CAD_CHECK(line_for("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                     "  setup top { access +Z }\n  op face_mill \"f\" {\n    was \"top_face\"\n    setup top\n    depth 1\n  }\n}\n") ==
            "BUILT");
  // A comment is not a statement.
  CAD_CHECK(line_for(part(std::string(kPocket) + "    # skip [2]\n  }\n")) == "BUILT");
}

CAD_TEST(names) {
  CAD_CHECK(spelled({"none", "units", "params", "process", "no_process", "setups", "ops", "unsupported", "stock", "op",
                     "statement"}));
  CAD_CHECK(static_cast<int>(BuildError::op) == 9 && static_cast<int>(BuildError::statement) == 10);
}
