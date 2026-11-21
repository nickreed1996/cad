// block_match_test.cpp — acceptance tests for T-196: signature, same_statement and match_blocks
// (cad/diff/block_match.hpp; docs/algorithms/merge.md, "Same statement, unchanged statement").
//
// - signature: the head text, with " {" for a block (an empty one too);
// - same_statement: layout, comments and number spelling do not count; the keyword, an argument, the
//   value, a block gained, a child changed, added, removed or reordered, and a change two levels down
//   all do;
// - match_blocks: by key; an op renamed with a `was` record (renamed mark, only for an old op with no
//   key match, the first unused new op that names it); unmatched old statements; `was` lines matched
//   like any statement; the kept marks (one move for a rotation, the renamed op takes part).
#include "cad/diff/block_match.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace d = cad::diff;

namespace {

cad::lang::SyntaxTree parse(const std::string& src) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return tree;
}

std::string part(const std::string& body) { return "part \"p\" {\n" + body + "}\n"; }

bool same(const std::string& x, const std::string& y) {
  const cad::lang::SyntaxTree a = parse(x);
  const cad::lang::SyntaxTree b = parse(y);
  return d::same_statement(a, a.root, b, b.root);
}

d::BlockMatch match(const std::string& old_body, const std::string& new_body) {
  const cad::lang::SyntaxTree a = parse(part(old_body));
  const cad::lang::SyntaxTree b = parse(part(new_body));
  return d::match_blocks(a, a.statements[a.root].body, b, b.statements[b.root].body);
}

const std::size_t N = d::kNoMatch;
using Pairs = std::vector<std::size_t>;
using Marks = std::vector<bool>;

const std::string kFace = "  op face_mill \"top_face\" { depth 1 }\n";
const std::string kSlot = "  op pocket \"cable_slot\" { depth 8 }\n";
const std::string kWire = "  op pocket \"wire_slot\" {\n    was \"cable_slot\"\n    depth 8\n  }\n";
const std::string kHole = "  op hole \"mount[1..4]\" { depth 10 }\n";

}  // namespace

CAD_TEST(signature_text) {
  const cad::lang::SyntaxTree t =
      parse(part("  units mm\n  param wall = 2.0mm\n  setup top {}\n  op pocket \"s\" { depth 8.0 }\n  note\n"));
  const std::vector<cad::lang::StmtId>& body = t.statements[t.root].body;
  CAD_REQUIRE(body.size() == 5);
  CAD_CHECK(d::signature(t, t.root) == "\"p\" {");
  CAD_CHECK(d::signature(t, body[0]) == "mm");
  CAD_CHECK(d::signature(t, body[1]) == "wall = 2mm");
  CAD_CHECK(d::signature(t, body[2]) == "top {");
  CAD_CHECK(d::signature(t, body[3]) == "pocket \"s\" {");
  CAD_CHECK(d::signature(t, body[4]).empty());
  CAD_CHECK(d::signature(t, t.statements[body[3]].body[0]) == "8");
}

CAD_TEST(same_statement_ignores_layout) {
  const std::string a = part("  units mm\n" + kFace + kSlot);
  CAD_CHECK(same(a, a));
  CAD_CHECK(same(a, "part \"p\" { units mm; op face_mill \"top_face\" {\n depth 1.0 # one\n}\n"
                    "# the slot\n op pocket   \"cable_slot\" { depth 8 } }\n"));
}

CAD_TEST(same_statement_sees_changes) {
  const std::string a = part("  units mm\n  param wall = 2mm\n" + kFace + kSlot);
  CAD_CHECK(!same(a, "asm \"p\" {\n  units mm\n  param wall = 2mm\n" + kFace + kSlot + "}\n"));  // keyword
  CAD_CHECK(!same(a, "part \"q\" {\n  units mm\n  param wall = 2mm\n" + kFace + kSlot + "}\n"));  // argument
  CAD_CHECK(!same(a, part("  units mm\n  param wall = 3mm\n" + kFace + kSlot)));                  // value
  CAD_CHECK(!same(a, part("  units mm\n  param wall = 2mm\n" + kSlot + kFace)));                  // order
  CAD_CHECK(!same(a, part("  units mm\n  param wall = 2mm\n" + kFace)));                          // removed
  CAD_CHECK(!same(a, part("  units mm\n  param wall = 2mm\n" + kFace + kSlot + kHole)));          // added
  CAD_CHECK(!same(a, part("  units mm\n  param wall = 2mm\n" + kFace +
                          "  op pocket \"cable_slot\" { depth 9 }\n")));                          // two levels down
  CAD_CHECK(!same(a, part("  units mm\n  param wall = 2mm\n" + kFace +
                          "  op pocket \"cable_slot\" { depth 8; setup top }\n")));               // child added below
  // A block gained, even an empty one, and the last child's keyword.
  CAD_CHECK(!same(part("  setup top\n"), part("  setup top {}\n")));
  CAD_CHECK(same(part("  setup top {}\n"), part("  setup top {\n  }\n")));
  CAD_CHECK(!same(part("  units mm\n  depth 1\n"), part("  units mm\n  width 1\n")));
}

CAD_TEST(match_by_key) {
  d::BlockMatch m = match("  units mm\n" + kFace + kSlot, "  units mm\n" + kFace + kSlot);
  CAD_CHECK(m.pair == Pairs({0, 1, 2}));
  CAD_CHECK(m.renamed == Marks({false, false, false}));
  CAD_CHECK(m.kept == Marks({true, true, true}));
  // Removed in the new block, and new statements the old one does not have.
  m = match("  units mm\n" + kFace + kSlot + kHole, kHole + "  material \"x\"\n  units inch\n");
  CAD_CHECK(m.pair == Pairs({2, N, N, 0}));
  CAD_CHECK(m.renamed == Marks({false, false, false, false}));
  // units (new 2) and the hole (new 0): one of the two moved; the kept one is the later old statement.
  CAD_CHECK(m.kept == Marks({false, false, false, true}));
  // Empty blocks.
  m = match("", kFace);
  CAD_CHECK(m.pair.empty() && m.renamed.empty() && m.kept.empty());
  m = match(kFace, "");
  CAD_CHECK(m.pair == Pairs({N}) && m.renamed == Marks({false}) && m.kept == Marks({false}));
  // Repeated keywords pair in order: note, note#2.
  m = match("  note 1\n  note 2\n", "  note 2\n  note 1\n  note 3\n");
  CAD_CHECK(m.pair == Pairs({0, 1}) && m.kept == Marks({true, true}));
}

CAD_TEST(match_renamed) {
  d::BlockMatch m = match(kFace + kSlot + kHole, kFace + kWire + kHole);
  CAD_CHECK(m.pair == Pairs({0, 1, 2}));
  CAD_CHECK(m.renamed == Marks({false, true, false}));
  CAD_CHECK(m.kept == Marks({true, true, true}));
  // No record: no match.
  m = match(kFace + kSlot, kFace + "  op pocket \"wire_slot\" { depth 8 }\n");
  CAD_CHECK(m.pair == Pairs({0, N}) && m.renamed == Marks({false, false}));
  // An op that kept its name matches by name, though another op's record names it.
  m = match(kSlot, kWire + kSlot);
  CAD_CHECK(m.pair == Pairs({1}) && m.renamed == Marks({false}));
  // Only an old op is looked up by record: a setup called cable_slot is not.
  m = match("  setup cable_slot\n", kWire);
  CAD_CHECK(m.pair == Pairs({N}) && m.renamed == Marks({false}));
  // The first unused new op that names it wins; a pattern op is renamed by its base.
  const std::string other = "  op pocket \"other\" {\n    was \"cable_slot\"\n  }\n";
  m = match(kSlot, other + kWire);
  CAD_CHECK(m.pair == Pairs({0}) && m.renamed == Marks({true}));
  // A new op already matched by its own name is not taken again for the record it carries.
  m = match(kSlot + "  op pocket \"other\" { depth 2 }\n", other + kWire);
  CAD_CHECK(m.pair == Pairs({1, 0}) && m.renamed == Marks({true, false}));
  m = match(kHole, "  op hole \"hole_m5[1..6]\" {\n    was \"mount\"\n    depth 10\n  }\n");
  CAD_CHECK(m.pair == Pairs({0}) && m.renamed == Marks({true}));
  // The renamed op moved to the front: it takes part in the kept marks like any pair.
  m = match(kFace + kHole + kSlot, kWire + kFace + kHole);
  CAD_CHECK(m.pair == Pairs({1, 2, 0}));
  CAD_CHECK(m.renamed == Marks({false, false, true}));
  CAD_CHECK(m.kept == Marks({true, true, false}));
}

CAD_TEST(match_was_lines_are_statements) {
  // Inside the op: the `was` line is matched by its key like any other statement.
  const cad::lang::SyntaxTree a = parse(part("  op pocket \"b\" {\n    was \"a\"\n    depth 8\n  }\n"));
  const cad::lang::SyntaxTree b =
      parse(part("  op pocket \"c\" {\n    was \"b\"\n    was \"a\"\n    depth 8\n  }\n"));
  const std::vector<cad::lang::StmtId>& A = a.statements[a.statements[a.root].body[0]].body;
  const std::vector<cad::lang::StmtId>& B = b.statements[b.statements[b.root].body[0]].body;
  const d::BlockMatch m = d::match_blocks(a, A, b, B);
  CAD_CHECK(m.pair == Pairs({0, 2}));  // was → was (the first one), depth → depth; was#2 is new
  CAD_CHECK(m.renamed == Marks({false, false}));
  CAD_CHECK(m.kept == Marks({true, true}));
}

CAD_TEST(match_kept_marks) {
  const std::string p1 = "  param a = 1\n", p2 = "  param b = 2\n", p3 = "  param c = 3\n",
                    p4 = "  param d = 4\n";
  // The first moved to the end: one move, not three.
  d::BlockMatch m = match(p1 + p2 + p3 + p4, p2 + p3 + p4 + p1);
  CAD_CHECK(m.pair == Pairs({3, 0, 1, 2}));
  CAD_CHECK(m.kept == Marks({false, true, true, true}));
  // An unmatched old statement in the middle is not kept and does not break the run.
  m = match(p1 + p2 + p3 + p4, p1 + p3 + p4);
  CAD_CHECK(m.pair == Pairs({0, N, 1, 2}));
  CAD_CHECK(m.kept == Marks({true, false, true, true}));
  // Reversed: only the last old statement is kept.
  m = match(p1 + p2 + p3, p3 + p2 + p1);
  CAD_CHECK(m.pair == Pairs({2, 1, 0}));
  CAD_CHECK(m.kept == Marks({false, false, true}));
}
