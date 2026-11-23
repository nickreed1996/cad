// part_statements_test.cpp — acceptance tests for T-229: block_takes and unknown_part_statement in
// cad/model/part_statements.hpp — which statements the part block, a process block and a setup
// block may hold, and the first one in the file that none of them takes.
//
// - block_takes: the keywords of each block, exactly and case-sensitively; a keyword of one block
//   is not one of another;
// - unknown_part_statement: nothing found in SPEC §0's bracket; an unknown statement directly in
//   the part, in a process block, in a setup block; the first in file order; op blocks and deeper
//   blocks are not looked into.
#include "cad/model/part_statements.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_statements.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::BlockKind;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

// "<line>:<keyword>" of the unknown statement of `part "p" {\n<lines>}\n` (the first of `lines` is
// line 2), "none" when there is none, "BAD" when the source does not parse or a result with
// found == false carries a statement.
std::string unknown(std::string_view lines) {
  const l::SyntaxTree t = parse("part \"p\" {\n" + std::string(lines) + "}\n");
  if (t.statements.empty()) return "BAD";
  const m::UnknownStmt u = m::unknown_part_statement(t, t.root);
  if (!u.found) return u.stmt == 0u ? "none" : "BAD";
  if (u.stmt >= t.statements.size()) return "BAD";
  return std::to_string(t.statements[u.stmt].line) + ":" + t.statements[u.stmt].keyword;
}

const char* kBracket = "  units mm\n"                                            // 2
                       "  material \"6061-T6\"\n"                                // 3
                       "  param depth = 8mm\n"                                   // 4
                       "  process mill_3axis { stock block(100, 60, 20) }\n"     // 5
                       "  setup top { access +Z }\n"                             // 6
                       "  op face_mill \"top_face\" {\n"                         // 7
                       "    setup top\n"                                         // 8
                       "    depth 1\n"                                           // 9
                       "  }\n";                                                  // 10

}  // namespace

CAD_TEST(the_keywords_of_each_block) {
  const std::vector<std::string_view> part = {"units", "material", "param", "process", "setup", "op"};
  const std::vector<std::string_view> process = {"stock", "tool", "rule"};
  const std::vector<std::string_view> setup = {"access"};
  const std::vector<std::string_view> every = {"units", "material", "param", "process", "setup", "op",
                                               "stock", "tool",     "rule",  "access"};
  for (const std::string_view k : every) {
    const auto in = [&](const std::vector<std::string_view>& v) {
      for (const std::string_view x : v)
        if (x == k) return true;
      return false;
    };
    CAD_CHECK(m::block_takes(BlockKind::part, k) == in(part));
    CAD_CHECK(m::block_takes(BlockKind::process, k) == in(process));
    CAD_CHECK(m::block_takes(BlockKind::setup, k) == in(setup));
  }
  // Exact and case-sensitive; an op's statements are not a part's.
  for (const BlockKind kind : {BlockKind::part, BlockKind::process, BlockKind::setup}) {
    for (const std::string_view k : {"", "Units", "unit", "units ", "params", "ops", "OP", "depth", "profile", "type",
                                     "pattern", "skip", "was", "part", "assembly", "sketch", "stocks", "tools",
                                     "rules", "Access", "acces", "x"}) {
      CAD_CHECK(!m::block_takes(kind, k));
    }
  }
}

CAD_TEST(the_bracket_has_none) {
  CAD_CHECK(unknown(kBracket) == "none");
  CAD_CHECK(unknown("") == "none");
  // A process with a tool table and rules; several setups and params.
  CAD_CHECK(unknown("  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n"
                    "    tool \"6mm endmill\" { diameter 6; reach 25 }\n    rule min_wall 1\n  }\n"
                    "  setup top { access +Z }\n  setup front { access -Y }\n  param a = 1\n  param b = 2\n") == "none");
  // A statement that is there twice, or in a bad form, is known: its reader reports it.
  CAD_CHECK(unknown("  units mm\n  units in\n  material\n  setup\n  process\n  param\n") == "none");
  CAD_CHECK(unknown("  setup top { access +Z; access -Z }\n  process a { stock; stock }\n") == "none");
}

CAD_TEST(directly_in_the_part) {
  CAD_CHECK(unknown(std::string(kBracket) + "  finish anodized\n") == "11:finish");
  CAD_CHECK(unknown("  unit mm\n" + std::string(kBracket)) == "2:unit");
  CAD_CHECK(unknown("  units mm\n  parm w = 2\n") == "3:parm");
  CAD_CHECK(unknown("  units mm\n  Setup top { access +Z }\n") == "3:Setup");
  CAD_CHECK(unknown("  units mm\n  notes { units in }\n") == "3:notes");
  // An op's statement at the part level, and a process' or a setup's.
  CAD_CHECK(unknown("  units mm\n  depth 8\n") == "3:depth");
  CAD_CHECK(unknown("  units mm\n  stock block(1, 2, 3)\n") == "3:stock");
  CAD_CHECK(unknown("  units mm\n  access +Z\n") == "3:access");
  CAD_CHECK(unknown("  units mm\n  was \"old\"\n") == "3:was");
}

CAD_TEST(in_a_process_or_setup_block) {
  CAD_CHECK(unknown("  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n    coolant flood\n  }\n") ==
            "5:coolant");
  CAD_CHECK(unknown("  process mill_3axis { stock block(1, 2, 3); access +Z }\n") == "2:access");
  CAD_CHECK(unknown("  process mill_3axis { units mm }\n") == "2:units");
  CAD_CHECK(unknown("  setup top {\n    access +Z\n    fixture vise\n  }\n") == "4:fixture");
  CAD_CHECK(unknown("  setup top { stock block(1, 2, 3) }\n") == "2:stock");
  CAD_CHECK(unknown("  setup top { acess +Z }\n") == "2:acess");
  // Every process and setup block is looked into, not only the first.
  CAD_CHECK(unknown("  setup top { access +Z }\n  setup front { access -Y }\n  setup back {\n    bogus\n  }\n") ==
            "5:bogus");
  CAD_CHECK(unknown("  process a { stock block(1, 2, 3) }\n  process b {\n    bogus\n  }\n") == "4:bogus");
}

CAD_TEST(the_first_in_file_order) {
  // Depth first: a block's statements come before the part's later ones.
  CAD_CHECK(unknown("  units mm\n  setup top {\n    aaa\n  }\n  zzz\n") == "4:aaa");
  CAD_CHECK(unknown("  units mm\n  zzz\n  setup top {\n    aaa\n  }\n") == "3:zzz");
  CAD_CHECK(unknown("  process p {\n    one\n    two\n  }\n  setup s {\n    three\n  }\n") == "3:one");
  CAD_CHECK(unknown("  bbb\n  aaa\n") == "2:bbb");
  CAD_CHECK(unknown("  setup s { access +Z; zzz; aaa }\n") == "2:zzz");
}

CAD_TEST(what_is_not_looked_into) {
  // An op block is unknown_statement's (T-225), kind by kind: nothing in it is reported here.
  CAD_CHECK(unknown("  units mm\n  op pocket \"a\" {\n    bogus 1\n    skip [2]\n  }\n") == "none");
  CAD_CHECK(unknown("  op whatever \"a\" {\n    bogus\n  }\n  op\n") == "none");
  // Deeper blocks belong to the statement that has them: a tool's, a stock's, an access'.
  CAD_CHECK(unknown("  process p {\n    tool \"t\" { diameter 6; bogus 1 }\n    stock block(1, 2, 3) { bogus }\n  }\n") ==
            "none");
  CAD_CHECK(unknown("  setup s {\n    access +Z { bogus }\n  }\n") == "none");
  // A part-level statement other than process and setup is not looked into either.
  CAD_CHECK(unknown("  units mm { bogus }\n  material \"x\" { bogus }\n  param a = 1 { bogus }\n") == "none");
  // Only the block of the statement asked about: `part` may be any block statement.
  const l::SyntaxTree t = parse("part \"p\" {\n  setup top {\n    access +Z\n    op\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::UnknownStmt u = m::unknown_part_statement(t, t.statements[t.root].body[0]);
  // Read as a part block, the setup's children are `access` (unknown to a part) and `op`.
  CAD_REQUIRE(u.found);
  CAD_CHECK(t.statements[u.stmt].keyword == "access" && t.statements[u.stmt].line == 3u);
}
