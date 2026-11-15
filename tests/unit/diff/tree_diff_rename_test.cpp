// tree_diff_rename_test.cpp — acceptance tests for T-185: renames in diff_trees and change_line
// (cad/diff/tree_diff.hpp, cad/diff/diff_text.hpp; D-013, docs/algorithms/rename.md).
//
// - an op renamed with a `was` record: one renamed change (where, keyword, both heads, the new key in
//   its path), written "~ op pocket "cable_slot" → pocket "wire_slot" (renamed)"; its children compared
//   under the new label; a renamed op that also moved (moved, then renamed); a kind changed with the
//   rename; a pattern op renamed by its base;
// - no record: removed and added, as before; an op that kept its name matches by name even when another
//   op's record names it; a record naming nothing; `was` lines never reported themselves (added,
//   removed or changed); the first unmatched new op with the record wins.
#include "cad/diff/diff_text.hpp"
#include "cad/diff/tree_diff.hpp"
#include "cad_test.hpp"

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

std::string text(const std::string& old_src, const std::string& new_src) {
  return d::diff_text(d::diff_trees(parse(old_src), parse(new_src)));
}

std::string part(const std::string& body) { return "part \"p\" {\n  units mm\n" + body + "}\n"; }

const std::string kFace = "  op face_mill \"top_face\" {\n    depth 1\n  }\n";
const std::string kSlot = "  op pocket \"cable_slot\" {\n    depth 8\n  }\n";
const std::string kWire = "  op pocket \"wire_slot\" {\n    was \"cable_slot\"\n    depth 8\n  }\n";
const std::string kArrow = " \xE2\x86\x92 ";

}  // namespace

CAD_TEST(renamed) {
  const std::vector<d::Change> c = d::diff_trees(parse(part(kFace + kSlot)), parse(part(kFace + kWire)));
  CAD_REQUIRE(c.size() == 1);
  CAD_CHECK(c[0].kind == d::ChangeKind::renamed);
  CAD_CHECK(c[0].where.empty() && c[0].keyword == "op");
  CAD_CHECK(c[0].old_head == "pocket \"cable_slot\"" && c[0].new_head == "pocket \"wire_slot\"");
  CAD_CHECK(!c[0].path.empty() && c[0].path.back() == "op wire_slot");
  CAD_CHECK(d::diff_text(c) == "~ op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (renamed)\n");

  const std::string deeper = "  op pocket \"wire_slot\" {\n    was \"cable_slot\"\n    depth 10\n  }\n";
  CAD_CHECK(text(part(kFace + kSlot), part(kFace + deeper)) ==
            "~ op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (renamed)\n"
            "~ op pocket \"wire_slot\": depth 8" + kArrow + "10\n");

  // Swapped with one other op: the longest kept run holds the renamed op, so top_face is the one moved.
  CAD_CHECK(text(part(kFace + kSlot), part(kWire + kFace)) ==
            "~ op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (renamed)\n"
            "> op face_mill \"top_face\" (moved)\n");
  // Moved past two ops that keep their order: moved, then renamed.
  const std::string kHole = "  op hole \"vent\" {\n    depth 2\n  }\n";
  CAD_CHECK(text(part(kFace + kSlot + kHole), part(kFace + kHole + kWire)) ==
            "> op pocket \"wire_slot\" (moved)\n"
            "~ op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (renamed)\n");

  const std::string as_hole = "  op hole \"vent\" {\n    was \"cable_slot\"\n    depth 8\n  }\n";
  CAD_CHECK(text(part(kSlot), part(as_hole)) == "~ op pocket \"cable_slot\"" + kArrow + "hole \"vent\" (renamed)\n");

  const std::string mount = "  op hole \"mount[1..4]\" {\n    depth 10\n  }\n";
  const std::string m5 = "  op hole \"hole_m5[1..4]\" {\n    was \"mount\"\n    depth 10\n  }\n";
  CAD_CHECK(text(part(mount), part(m5)) == "~ op hole \"mount[1..4]\"" + kArrow + "hole \"hole_m5[1..4]\" (renamed)\n");
  const std::string m5_pat = "  op hole \"hole_m5[1..6]\" {\n    was \"mount[1..4]\"\n    depth 10\n  }\n";
  CAD_CHECK(text(part(mount), part(m5_pat)) ==
            "~ op hole \"mount[1..4]\"" + kArrow + "hole \"hole_m5[1..6]\" (renamed)\n");  // record by base

  // Renamed twice across versions: either record matches.
  const std::string twice = "  op pocket \"tray\" {\n    was \"wire_slot\"\n    was \"cable_slot\"\n    depth 8\n  }\n";
  CAD_CHECK(text(part(kSlot), part(twice)) == "~ op pocket \"cable_slot\"" + kArrow + "pocket \"tray\" (renamed)\n");
  CAD_CHECK(text(part(kWire), part(twice)) == "~ op pocket \"wire_slot\"" + kArrow + "pocket \"tray\" (renamed)\n");
}

CAD_TEST(not_renamed) {
  const std::string wire_no_record = "  op pocket \"wire_slot\" {\n    depth 8\n  }\n";
  CAD_CHECK(text(part(kSlot), part(wire_no_record)) == "- op pocket \"cable_slot\"\n+ op pocket \"wire_slot\"\n");
  // cable_slot kept its name: it matches by name; the op whose record names it is new.
  CAD_CHECK(text(part(kSlot), part(kSlot + kWire)) == "+ op pocket \"wire_slot\"\n");
  // A record that names no old op, and records added or removed, are never reported.
  const std::string slot_with_record = "  op pocket \"cable_slot\" {\n    was \"ghost\"\n    depth 8\n  }\n";
  CAD_CHECK(text(part(kSlot), part(slot_with_record)).empty());
  CAD_CHECK(text(part(slot_with_record), part(kSlot)).empty());
  CAD_CHECK(text(part(kWire), part(kWire)).empty());
  const std::string wire_other_record = "  op pocket \"wire_slot\" {\n    was \"other\"\n    depth 8\n  }\n";
  CAD_CHECK(text(part(kWire), part(wire_other_record)).empty());
  // Only an op's record renames an op: a setup with a `was` line is a new setup.
  const std::string setup_record = "  setup top {\n    was \"cable_slot\"\n  }\n";
  CAD_CHECK(text(part(kSlot), part(setup_record)) == "- op pocket \"cable_slot\"\n+ setup top\n");
  // Two new ops both claim the old one: the first in block order is the rename, the other is added.
  const std::string tray = "  op pocket \"tray\" {\n    was \"cable_slot\"\n    depth 8\n  }\n";
  CAD_CHECK(text(part(kSlot), part(kWire + tray)) ==
            "~ op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (renamed)\n+ op pocket \"tray\"\n");
}

CAD_TEST(line) {
  d::Change c;
  c.kind = d::ChangeKind::renamed;
  c.where = "assembly \"a\"";
  c.keyword = "op";
  c.old_head = "pocket \"x\"";
  c.new_head = "pocket \"y\"";
  CAD_CHECK(d::change_line(c) == "~ assembly \"a\": op pocket \"x\"" + kArrow + "pocket \"y\" (renamed)");
}
