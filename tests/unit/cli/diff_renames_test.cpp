// diff_renames_test.cpp — acceptance tests for T-186: op_renames and rename_face in
// cad/diff/renames.hpp, and `cad diff --faces` / `--checks` mapping the old build's names through the
// renames recorded in the new version (D-013, docs/algorithms/rename.md).
//
// - op_renames: every `was` of every op of the root block, in block order and record order, as (old
//   base, new base); pattern names reduced to their base; a record naming an op still present skipped;
//   records that are not Strings, statements that are not ops, nested blocks ignored;
// - rename_face: the op part (before the first '.' or '[') replaced by the first matching rename;
//   names of other ops, and names without an op part match, unchanged;
// - run_diff: SPEC §0's bracket against itself renamed (no face or check change), renamed and deeper
//   (only the floor moved / the depth results changed, under the new names), renamed without a record
//   (faces disappeared and appeared, as before).
#include "cad/cli/diff_cmd.hpp"
#include "cad/diff/renames.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace c = cad::cli;
namespace d = cad::diff;

namespace {

cad::lang::SyntaxTree parse(const std::string& src) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return tree;
}

std::string bracket(const std::string& slot_name, const std::string& record, const std::string& depth) {
  return "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"" + slot_name + "\" {\n" + record +
         "    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth " + depth + "\n    corner_radius 3\n  }\n"
         "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
}

c::DiffInput input(std::string name, std::string text) {
  c::DiffInput in;
  in.name = std::move(name);
  in.text = std::move(text);
  return in;
}

c::DiffOptions level(bool faces) {
  c::DiffOptions o;
  o.faces = faces;
  o.checks = !faces;
  return o;
}

}  // namespace

CAD_TEST(renames_of_a_tree) {
  const cad::lang::SyntaxTree t = parse(
      "part \"p\" {\n  op pocket \"tray\" {\n    was \"wire_slot\"\n    was \"cable_slot\"\n  }\n"
      "  op hole \"hole_m5[1..4]\" {\n    was \"mount[1..4]\"\n    was gone\n  }\n"
      "  op pocket \"kept\" {\n    was \"tray\"\n  }\n"
      "  setup top {\n    was \"x\"\n  }\n"
      "  op pocket \"outer\" {\n    inner {\n      was \"deep\"\n    }\n  }\n}\n");
  const std::vector<d::OpRename> r = d::op_renames(t);
  CAD_REQUIRE(r.size() == 3);
  CAD_CHECK(r[0].old_base == "wire_slot" && r[0].new_base == "tray");
  CAD_CHECK(r[1].old_base == "cable_slot" && r[1].new_base == "tray");
  CAD_CHECK(r[2].old_base == "mount" && r[2].new_base == "hole_m5");
  CAD_CHECK(d::op_renames(parse("part \"p\" {\n}\n")).empty());
}

CAD_TEST(face_names) {
  const std::vector<d::OpRename> r = {{"cable_slot", "wire_slot"}, {"mount", "hole_m5"}, {"mount", "other"}};
  CAD_CHECK(d::rename_face("cable_slot.floor", r) == "wire_slot.floor");
  CAD_CHECK(d::rename_face("cable_slot.corner[+X+Y]", r) == "wire_slot.corner[+X+Y]");
  CAD_CHECK(d::rename_face("mount[2].bore", r) == "hole_m5[2].bore");  // the first match
  CAD_CHECK(d::rename_face("mount", r) == "hole_m5");
  CAD_CHECK(d::rename_face("cable_slot2.floor", r) == "cable_slot2.floor");
  CAD_CHECK(d::rename_face("top_face.floor{cable_slot.wall[+X]}", r) == "top_face.floor{cable_slot.wall[+X]}");
  CAD_CHECK(d::rename_face("stock.bottom", r) == "stock.bottom");
  CAD_CHECK(d::rename_face("", r).empty());
  CAD_CHECK(d::rename_face("cable_slot.floor", std::vector<d::OpRename>{}) == "cable_slot.floor");
}

CAD_TEST(levels) {
  const std::string base = bracket("cable_slot", "", "8");
  const std::string renamed = bracket("wire_slot", "    was \"cable_slot\"\n", "8");
  const std::string deeper = bracket("wire_slot", "    was \"cable_slot\"\n", "10");
  for (const bool faces : {true, false}) {
    const c::DiffRun r = c::run_diff(level(faces), input("old.part", base), input("new.part", renamed));
    CAD_CHECK(r.status == 0 && r.out.empty() && r.err.empty());
  }
  c::DiffRun r = c::run_diff(level(true), input("old.part", base), input("new.part", deeper));
  CAD_CHECK(r.status == 1 && r.out == "> wire_slot.floor moved -2 Z\n");
  r = c::run_diff(level(false), input("old.part", base), input("new.part", deeper));
  CAD_CHECK(r.status == 1 &&
            r.out ==
                "~ wire_slot.corner[+X-Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
                "~ wire_slot.corner[+X+Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
                "~ wire_slot.corner[-X+Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
                "~ wire_slot.corner[-X-Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
                "~ wire_slot.floor: floor_thickness 11 \xE2\x86\x92 9 ok\n");
  // Without the record the faces are different ones.
  r = c::run_diff(level(true), input("old.part", base), input("new.part", bracket("wire_slot", "", "8")));
  CAD_CHECK(r.status == 1 && r.out.rfind("- cable_slot.floor\n", 0) == 0 &&
            r.out.find("+ wire_slot.floor\n") != std::string::npos);
  // The old version's own records are not used: only the new version says what was renamed.
  r = c::run_diff(level(true), input("old.part", renamed), input("new.part", base));
  CAD_CHECK(r.status == 1 && r.out.rfind("- wire_slot.floor\n", 0) == 0);
}
