// diff_checks_test.cpp — acceptance tests for T-177: `cad diff --checks`, the checks level of the
// diff (SPEC §7.1), in parse_diff_args and run_diff of cad/cli/diff_cmd.hpp.
//
// - parse_diff_args: "--checks" before files-only sets checks (repeatable); after "--" it is a file;
//   with --faces too: the error "--faces and --checks cannot be combined"; the git form never sets it;
// - run_diff with checks: SPEC §0's bracket against itself (status 0, nothing printed); the slot 2 mm
//   deeper (four corner depth ratios and the floor thickness changed); SPEC §5.5's 1/4in endmill added
//   (the four corners broken); a side whose rules do not apply, does not parse, is not a part or does
//   not build: status 2 and its line, old side first;
// - --faces still prints the identity level.
#include "cad/cli/diff_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

std::string bracket(const std::string& depth, const std::string& process_extra) {
  return "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20)" +
         process_extra + " }\n  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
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

c::DiffOptions checks() {
  c::DiffOptions o;
  o.checks = true;
  o.old_file = "old.part";
  o.new_file = "new.part";
  return o;
}

const char* kTool = "; tool \"1/4in endmill\" { diameter 6.35mm; reach 25mm }";
const char* kBadRule = "; rule min_walls = 2";

}  // namespace

CAD_TEST(parse_checks) {
  std::string error = "untouched";
  std::optional<c::DiffOptions> o = c::parse_diff_args(Args{"--checks", "a.part", "b.part"}, error);
  CAD_CHECK(o.has_value() && o->checks && !o->faces && !o->git && o->old_file == "a.part");
  o = c::parse_diff_args(Args{"a.part", "--checks", "b.part", "--checks"}, error);
  CAD_CHECK(o.has_value() && o->checks && o->new_file == "b.part");
  o = c::parse_diff_args(Args{"a.part", "b.part"}, error);
  CAD_CHECK(o.has_value() && !o->checks && !o->faces);
  o = c::parse_diff_args(Args{"--", "--checks", "b.part"}, error);
  CAD_CHECK(o.has_value() && !o->checks && o->old_file == "--checks");
  o = c::parse_diff_args(Args{"--git", "p", "o", "1", "m", "n", "2", "m"}, error);
  CAD_CHECK(o.has_value() && o->git && !o->checks);
  CAD_CHECK(error == "untouched");
  CAD_CHECK(!c::parse_diff_args(Args{"--faces", "--checks", "a.part", "b.part"}, error).has_value());
  CAD_CHECK(error == "--faces and --checks cannot be combined");
  error = "x";
  CAD_CHECK(!c::parse_diff_args(Args{"a.part", "--checks", "b.part", "--faces"}, error).has_value());
  CAD_CHECK(error == "--faces and --checks cannot be combined");
  CAD_CHECK(!c::parse_diff_args(Args{"--checks", "a.part"}, error).has_value());
  CAD_CHECK(error == "expected two files");
}

CAD_TEST(checks_level) {
  const std::string base = bracket("8", "");
  c::DiffRun r = c::run_diff(checks(), input("old.part", base), input("new.part", base));
  CAD_CHECK(r.status == 0 && r.out.empty() && r.err.empty());

  r = c::run_diff(checks(), input("old.part", base), input("new.part", bracket("10", "")));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out ==
            "~ cable_slot.corner[+X-Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
            "~ cable_slot.corner[+X+Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
            "~ cable_slot.corner[-X+Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
            "~ cable_slot.corner[-X-Y]: corner_depth_ratio 2.667 \xE2\x86\x92 3.333 ok\n"
            "~ cable_slot.floor: floor_thickness 11 \xE2\x86\x92 9 ok\n");

  r = c::run_diff(checks(), input("old.part", base), input("new.part", bracket("8", kTool)));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out ==
            "~ cable_slot.corner[+X-Y]: corner_radius 3 \xE2\x86\x92 3 FAIL (broken)\n"
            "~ cable_slot.corner[+X+Y]: corner_radius 3 \xE2\x86\x92 3 FAIL (broken)\n"
            "~ cable_slot.corner[-X+Y]: corner_radius 3 \xE2\x86\x92 3 FAIL (broken)\n"
            "~ cable_slot.corner[-X-Y]: corner_radius 3 \xE2\x86\x92 3 FAIL (broken)\n");
  r = c::run_diff(checks(), input("old.part", bracket("8", kTool)), input("new.part", base));
  CAD_CHECK(r.status == 1 && r.out.find("FAIL") == std::string::npos && r.out.find("(fixed)") != std::string::npos);

  // --faces is unchanged.
  c::DiffOptions f;
  f.faces = true;
  r = c::run_diff(f, input("old.part", base), input("new.part", bracket("10", "")));
  CAD_CHECK(r.status == 1 && r.out == "> cable_slot.floor moved -2 Z\n");
}

CAD_TEST(failures) {
  const std::string base = bracket("8", "");
  const std::string deep =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  c::DiffRun r = c::run_diff(checks(), input("old.part", base), input("new.part", bracket("8", kBadRule)));
  CAD_CHECK(r.status == 2 && r.out.empty() &&
            r.err == "new.part: error: its rules do not apply (cad check new.part says why)\n");
  r = c::run_diff(checks(), input("old.part", bracket("8", kBadRule)), input("new.part", bracket("8", kBadRule)));
  CAD_CHECK(r.status == 2 && r.err == "old.part: error: its rules do not apply (cad check old.part says why)\n");
  r = c::run_diff(checks(), input("old.part", "part \"p\" {\n"), input("new.part", base));
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "old.part:2:1: error: expected '}'\n");
  r = c::run_diff(checks(), input("old.part", base), input("new.part", "assembly \"a\" {\n}\n"));
  CAD_CHECK(r.status == 2 && r.err == "new.part:1:1: error: not a part: cad diff --checks compares `part` files\n");
  r = c::run_diff(checks(), input("old.part", deep), input("new.part", deep));
  CAD_CHECK(r.status == 2 && r.err == "old.part:5:3: error: op \"f\": op: too_deep\n");
  r = c::run_diff(checks(), input("old.part", base), input("new.part", deep));
  CAD_CHECK(r.status == 2 && r.err == "new.part:5:3: error: op \"f\": op: too_deep\n");
}
