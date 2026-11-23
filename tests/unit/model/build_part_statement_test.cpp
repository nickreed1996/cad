// build_part_statement_test.cpp — acceptance tests for T-231: build_part refuses a statement the
// part block, or a process or setup block in it, does not take (BuildError::part_statement,
// cad/model/build.hpp; unknown_part_statement of T-229), and the line `cad build` prints for it
// (cad/model/build_report.hpp).
//
// - a typo or a stray statement in the part, in a process block, in a setup block: the error, the
//   statement, an empty state, and the printed line at the statement;
// - the first in file order;
// - it is the first check of the build: before units, params, process, setups, the op list, and
//   before an op's own unknown statement;
// - files that build as before;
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

// `part "p" {` + lines + `}`: the first of `lines` is line 2.
std::string part(std::string_view lines) { return "part \"p\" {\n" + std::string(lines) + "}\n"; }

const char* kUnits = "  units mm\n";                                            // 2
const char* kProcess = "  process mill_3axis { stock block(100, 60, 20) }\n";   // 3
const char* kSetup = "  setup top { access +Z }\n";                             // 4
const char* kOp = "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n";   // 5 .. 8

std::string good() { return std::string(kUnits) + kProcess + kSetup + kOp; }

// build_part fails with BuildError::part_statement at a statement on `line` with `keyword`, and
// nothing else is set: no op index, no expression, no runner result, no state.
bool refused(std::string_view src, std::uint32_t line, std::string_view keyword) {
  const Built b = build(src);
  if (!b.parsed || b.r.error != BuildError::part_statement) return false;
  if (b.r.stmt == 0u || b.r.stmt >= b.tree.statements.size()) return false;
  const l::Statement& s = b.tree.statements[b.r.stmt];
  return s.line == line && s.keyword == keyword && b.r.op == 0u && b.r.expr == 0u &&
         b.r.run.error == m::RunError::none && b.r.state.names.empty() && b.r.state.body.faces.empty();
}

// True when error_name(E(i)) == want[i] for every i, and the names past the end are "unknown".
bool spelled(const std::vector<std::string_view>& want) {
  for (std::size_t i = 0; i < want.size(); ++i)
    if (m::error_name(static_cast<BuildError>(i)) != want[i]) return false;
  return m::error_name(static_cast<BuildError>(want.size())) == "unknown" &&
         m::error_name(static_cast<BuildError>(255)) == "unknown";
}

}  // namespace

CAD_TEST(in_the_part_block) {
  // A stray statement after everything else: today it is ignored.
  const std::string finish = part(good() + "  finish anodized\n");
  CAD_CHECK(refused(finish, 9, "finish"));
  CAD_CHECK(line_for(finish) == "p.part:9:3: error: unknown statement: finish\n");
  // A typo for param: today the part builds without the parameter being defined.
  const std::string parm = part(std::string(kUnits) + "  parm w = 2\n" + kProcess + kSetup + kOp);
  CAD_CHECK(refused(parm, 3, "parm"));
  CAD_CHECK(line_for(parm) == "p.part:3:3: error: unknown statement: parm\n");
  // An op's statement at the part level; a statement with a block.
  CAD_CHECK(refused(part(good() + "  depth 8\n"), 9, "depth"));
  CAD_CHECK(refused(part(good() + "  was \"old\"\n"), 9, "was"));
  CAD_CHECK(refused(part(good() + "  notes {\n    units in\n  }\n"), 9, "notes"));
}

CAD_TEST(in_a_process_or_setup_block) {
  const std::string coolant = part(std::string(kUnits) +
                                   "  process mill_3axis {\n    stock block(100, 60, 20)\n    coolant flood\n  }\n" + kSetup + kOp);
  CAD_CHECK(refused(coolant, 5, "coolant"));
  CAD_CHECK(line_for(coolant) == "p.part:5:5: error: unknown statement: coolant\n");
  const std::string acess = part(std::string(kUnits) + kProcess + "  setup top { access +Z; acess -Z }\n" + kOp);
  CAD_CHECK(refused(acess, 4, "acess"));
  CAD_CHECK(line_for(acess) == "p.part:4:26: error: unknown statement: acess\n");
  CAD_CHECK(refused(part(std::string(kUnits) + kProcess + kSetup + "  setup front {\n    access -Y\n    fixture vise\n  }\n" + kOp),
                    7, "fixture"));
}

CAD_TEST(the_first_in_file_order) {
  CAD_CHECK(refused(part(good() + "  zzz\n  aaa\n"), 9, "zzz"));
  CAD_CHECK(refused(part(std::string(kUnits) + kProcess + "  setup top {\n    access +Z\n    aaa\n  }\n  zzz\n" + kOp), 6, "aaa"));
  CAD_CHECK(refused(part(std::string(kUnits) + "  zzz\n" + kProcess + "  setup top {\n    access +Z\n    aaa\n  }\n" + kOp), 3, "zzz"));
}

CAD_TEST(it_is_the_first_check) {
  // Before units: `unit mm` is a typo for units, and that is what the line says — not "units: missing".
  CAD_CHECK(line_for(part(std::string("  unit mm\n") + kProcess + kSetup + kOp)) == "p.part:2:3: error: unknown statement: unit\n");
  CAD_CHECK(line_for(part(std::string(kProcess) + kSetup + kOp)) == "p.part:1:1: error: units: missing\n");
  // Before params, process, setups and the op list, whatever is wrong with them.
  CAD_CHECK(line_for(part(std::string(kUnits) + "  param w = 2 * q\n  bogus\n")) == "p.part:4:3: error: unknown statement: bogus\n");
  CAD_CHECK(line_for(part(std::string(kUnits) + "  process mill_3axis { stock block(100, 0, 20) }\n  bogus\n")) ==
            "p.part:4:3: error: unknown statement: bogus\n");
  CAD_CHECK(line_for(part(std::string(kUnits) + "  bogus\n")) == "p.part:3:3: error: unknown statement: bogus\n");
  CAD_CHECK(line_for(part(std::string(kUnits) + kProcess + "  setup Top { access +Z }\n  bogus\n")) ==
            "p.part:5:3: error: unknown statement: bogus\n");
  CAD_CHECK(line_for(part(good() + "  op pocket \"top_face\" {\n  }\n  bogus\n")) == "p.part:11:3: error: unknown statement: bogus\n");
  CAD_CHECK(line_for(part(good() + "  op extrude \"e\" {\n  }\n  bogus\n")) == "p.part:11:3: error: unknown statement: bogus\n");
  // Before an op's own unknown statement, even when the op comes first in the file.
  CAD_CHECK(line_for(part(std::string(kUnits) + kProcess + kSetup +
                          "  op face_mill \"f\" {\n    setup top\n    depth 1\n    feed 300\n  }\n  bogus\n")) ==
            "p.part:10:3: error: unknown statement: bogus\n");
  // ... and the op's is still reported when the part's blocks are fine.
  CAD_CHECK(line_for(part(std::string(kUnits) + kProcess + kSetup +
                          "  op face_mill \"f\" {\n    setup top\n    depth 1\n    feed 300\n  }\n")) ==
            "p.part:8:5: error: unknown statement in this op: feed\n");
  // The other errors of the part's statements are as they were.
  CAD_CHECK(line_for(part(std::string(kUnits) + "  param w = 2 * q\n")) == "p.part:3:17: error: param: eval\n");
  CAD_CHECK(line_for(part(std::string(kUnits) + kProcess + "  setup Top { access +Z }\n")) == "p.part:4:3: error: setup: bad_name\n");
}

CAD_TEST(files_that_build_as_before) {
  CAD_CHECK(line_for(part(good())) == "BUILT");
  // SPEC §0's bracket header: a material, a parameter, a tool table and rules, two setups.
  CAD_CHECK(line_for(part(std::string(kUnits) + "  material \"6061-T6\"\n  param d = 1mm\n"
                          "  process mill_3axis {\n    stock block(100, 60, 20)\n"
                          "    tool \"6mm endmill\" { diameter 6; reach 25 }\n    rule min_wall 1\n  }\n"
                          "  setup top { access +Z }\n  setup front { access -Y }\n"
                          "  op face_mill \"top_face\" {\n    setup top\n    depth d\n  }\n")) == "BUILT");
  // A comment is not a statement; an op's block is the op's (T-227).
  CAD_CHECK(line_for(part(good() + "  # finish anodized\n")) == "BUILT");
  CAD_CHECK(line_for(part(std::string(kUnits) + kProcess + kSetup +
                          "  op face_mill \"f\" {\n    was \"top_face\"\n    setup top\n    depth 1\n  }\n")) == "BUILT");
}

CAD_TEST(names) {
  CAD_CHECK(spelled({"none", "units", "params", "process", "no_process", "setups", "ops", "unsupported", "stock", "op",
                     "statement", "part_statement"}));
  CAD_CHECK(static_cast<int>(BuildError::statement) == 10 && static_cast<int>(BuildError::part_statement) == 11);
}
