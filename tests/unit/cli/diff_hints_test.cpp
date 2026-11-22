// diff_hints_test.cpp — acceptance tests for T-204: run_diff prints the possible renames after the
// source diff (cad/cli/diff_cmd.hpp, cad/diff/rename_hints.hpp; SPEC §3.5.2).
//
// - plain form and git form: the removed and added lines, then the "? ... (possible rename)" line;
// - a recorded rename, an op that also changed, and identical files: no hint;
// - the hint lines come after every change line; the status is the source diff's;
// - the other levels (--faces, --checks, --geometry) print no hint.
#include "cad/cli/diff_cmd.hpp"
#include "cad_test.hpp"

#include <string>

namespace c = cad::cli;

namespace {

const std::string kArrow = " \xE2\x86\x92 ";

std::string bracket(const std::string& slot_name, const std::string& depth, const std::string& extra = "") {
  return "part \"bracket\" {\n"
         "  units mm\n"
         "  material \"6061-T6\"\n"
         "  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n"
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"" + slot_name + "\" {\n" + extra +
         "    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth " + depth + "\n    corner_radius 3\n  }\n"
         "}\n";
}

c::DiffInput input(const std::string& name, const std::string& text) {
  c::DiffInput in;
  in.name = name;
  in.text = text;
  return in;
}

c::DiffRun plain(const std::string& old_text, const std::string& new_text, const c::DiffOptions& opt = {}) {
  c::DiffOptions o = opt;
  o.old_file = "old.part";
  o.new_file = "new.part";
  return c::run_diff(o, input("old.part", old_text), input("new.part", new_text));
}

const std::string kRemoved = "- op pocket \"cable_slot\"\n";
const std::string kAdded = "+ op pocket \"wire_slot\"\n";
const std::string kHint = "? op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (possible rename)\n";

}  // namespace

CAD_TEST(plain_form) {
  const c::DiffRun r = plain(bracket("cable_slot", "8"), bracket("wire_slot", "8"));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out == kRemoved + kAdded + kHint);
}

CAD_TEST(git_form) {
  c::DiffOptions opt;
  opt.git = true;
  opt.path = "parts/bracket.part";
  const c::DiffRun r = c::run_diff(opt, input("a", bracket("cable_slot", "8")), input("b", bracket("wire_slot", "8")));
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == "cad diff parts/bracket.part\n" + kRemoved + kAdded + kHint);
  // No change: the git form's own line, no hint.
  const c::DiffRun same = c::run_diff(opt, input("a", bracket("cable_slot", "8")), input("b", bracket("cable_slot", "8")));
  CAD_CHECK(same.out == "cad diff parts/bracket.part\nno change in meaning\n");
}

CAD_TEST(no_hint) {
  // Recorded: the renamed line, nothing else.
  c::DiffRun r = plain(bracket("cable_slot", "8"), bracket("wire_slot", "8", "    was \"cable_slot\"\n"));
  CAD_CHECK(r.status == 1);
  CAD_CHECK(r.out == "~ op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (renamed)\n");
  // The op also changed: a removal and an addition, not offered.
  r = plain(bracket("cable_slot", "8"), bracket("wire_slot", "9"));
  CAD_CHECK(r.status == 1 && r.out == kRemoved + kAdded);
  // Identical files.
  r = plain(bracket("cable_slot", "8"), bracket("cable_slot", "8"));
  CAD_CHECK(r.status == 0 && r.out.empty());
}

CAD_TEST(hints_come_last) {
  // Another change after the pocket in the file: every change line first, then the hint.
  const std::string hole = "  op hole \"mount\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
                           "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (1, 1))\n  }\n}\n";
  std::string old_text = bracket("cable_slot", "8");
  std::string new_text = bracket("wire_slot", "8");
  old_text.replace(old_text.size() - 2, 2, hole);
  new_text.replace(new_text.size() - 2, 2, hole);
  const std::string::size_type at = new_text.rfind("depth 10");
  CAD_REQUIRE(at != std::string::npos);
  new_text.replace(at, 8, "depth 12");
  const c::DiffRun r = plain(old_text, new_text);
  CAD_CHECK(r.status == 1);
  CAD_CHECK(r.out == kRemoved + kAdded + "~ op hole \"mount\": depth 10" + kArrow + "12\n" + kHint);
}

CAD_TEST(other_levels_print_no_hint) {
  c::DiffOptions faces;
  faces.faces = true;
  c::DiffRun r = plain(bracket("cable_slot", "8"), bracket("wire_slot", "8"), faces);
  CAD_CHECK(r.out.find("possible rename") == std::string::npos);
  CAD_CHECK(r.out.find("cable_slot.floor") != std::string::npos);  // the faces did change names
  c::DiffOptions checks;
  checks.checks = true;
  r = plain(bracket("cable_slot", "8"), bracket("wire_slot", "8"), checks);
  CAD_CHECK(r.out.find("possible rename") == std::string::npos);
  c::DiffOptions geometry;
  geometry.geometry = true;
  r = plain(bracket("cable_slot", "8"), bracket("wire_slot", "8"), geometry);
  CAD_CHECK(r.status == 0 && r.out.empty());
}
