// check_cmd_test.cpp — acceptance tests for T-161: parse_check_args and run_check in
// cad/cli/check_cmd.hpp (`cad check`, SPEC §5, docs/algorithms/checks.md).
//
// - arguments, and every refusal;
// - SPEC §0's bracket: status 0 with the count line only (failures only by default); --all: all 27
//   lines, exactly;
// - SPEC §5.5's tool: status 1 and the four corner failures;
// - a project rule file (--rules): its rules apply; an error in it names the rule file;
// - status 2 for anything that stops the check: a file that does not parse (the part or the rule file),
//   not a part, a part that does not build, a rule error in the part.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

std::string refusal(const Args& a) {
  std::string error = "unchanged";
  const std::optional<c::CheckOptions> o = c::parse_check_args(std::span<const std::string_view>(a.data(), a.size()), error);
  return o ? std::string("OK") : error;
}

std::optional<c::CheckOptions> parse(const Args& a) {
  std::string error;
  return c::parse_check_args(std::span<const std::string_view>(a.data(), a.size()), error);
}

std::string spec(std::string_view process_extra) {
  return std::string(
             "part \"bracket\" {\n"
             "  units mm\n"
             "  material \"6061-T6\"\n"
             "  process mill_3axis {\n"
             "    stock block(100, 60, 20)\n") +
         std::string(process_extra) +
         "  }\n"
         "  setup top { access +Z }\n"
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket    \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth 8\n    corner_radius 3        # >= 6mm endmill radius; checked by mill_3axis rules\n  }\n"
         "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n"
         "}\n";
}

c::CheckOptions opts(bool all) {
  c::CheckOptions o;
  o.file = "bracket.part";
  o.all = all;
  return o;
}

const char* kAll =
    "ok   cable_slot.corner[+X-Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n"
    "ok   cable_slot.corner[+X-Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n"
    "ok   cable_slot.corner[+X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n"
    "ok   cable_slot.corner[+X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n"
    "ok   cable_slot.corner[-X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n"
    "ok   cable_slot.corner[-X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n"
    "ok   cable_slot.corner[-X-Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n"
    "ok   cable_slot.corner[-X-Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n"
    "ok   top_face.floor: reach 1 >= 0 (access)\n"
    "ok   cable_slot.floor: reach 1 >= 0 (access)\n"
    "ok   cable_slot.wall[-Y]: reach 0 >= 0 (access)\n"
    "ok   cable_slot.corner[+X-Y]: reach 1 >= 1 (access)\n"
    "ok   cable_slot.wall[+X]: reach 0 >= 0 (access)\n"
    "ok   cable_slot.corner[+X+Y]: reach 1 >= 1 (access)\n"
    "ok   cable_slot.wall[+Y]: reach 0 >= 0 (access)\n"
    "ok   cable_slot.corner[-X+Y]: reach 1 >= 1 (access)\n"
    "ok   cable_slot.wall[-X]: reach 0 >= 0 (access)\n"
    "ok   cable_slot.corner[-X-Y]: reach 1 >= 1 (access)\n"
    "ok   mount[1].bore: reach 1 >= 1 (access)\n"
    "ok   mount[1].floor: reach 1 >= 0 (access)\n"
    "ok   mount[2].bore: reach 1 >= 1 (access)\n"
    "ok   mount[2].floor: reach 1 >= 0 (access)\n"
    "ok   mount[3].bore: reach 1 >= 1 (access)\n"
    "ok   mount[3].floor: reach 1 >= 0 (access)\n"
    "ok   mount[4].bore: reach 1 >= 1 (access)\n"
    "ok   mount[4].floor: reach 1 >= 0 (access)\n"
    "ok   top_face.floor: floor_thickness 19 >= 1 (min_floor)\n"
    "ok   cable_slot.floor: floor_thickness 11 >= 1 (min_floor)\n"
    "ok   cable_slot.wall[-Y]: wall_thickness 24 >= 1 (min_wall)\n"
    "ok   cable_slot.corner[+X-Y]: wall_thickness 23.507 >= 1 (min_wall)\n"
    "ok   cable_slot.wall[+X]: wall_thickness 30 >= 1 (min_wall)\n"
    "ok   cable_slot.corner[+X+Y]: wall_thickness 23.507 >= 1 (min_wall)\n"
    "ok   cable_slot.wall[+Y]: wall_thickness 24 >= 1 (min_wall)\n"
    "ok   cable_slot.corner[-X+Y]: wall_thickness 23.507 >= 1 (min_wall)\n"
    "ok   cable_slot.wall[-X]: wall_thickness 30 >= 1 (min_wall)\n"
    "ok   cable_slot.corner[-X-Y]: wall_thickness 23.507 >= 1 (min_wall)\n"
    "ok   mount[1].bore: wall_thickness 7.913 >= 1 (min_wall)\n"
    "ok   mount[1].floor: floor_thickness 9 >= 1 (min_floor)\n"
    "ok   mount[2].bore: wall_thickness 7.913 >= 1 (min_wall)\n"
    "ok   mount[2].floor: floor_thickness 9 >= 1 (min_floor)\n"
    "ok   mount[3].bore: wall_thickness 7.913 >= 1 (min_wall)\n"
    "ok   mount[3].floor: floor_thickness 9 >= 1 (min_floor)\n"
    "ok   mount[4].bore: wall_thickness 7.913 >= 1 (min_wall)\n"
    "ok   mount[4].floor: floor_thickness 9 >= 1 (min_floor)\n"
    "ok   mount[1].bore & mount[2].bore & mount[3].bore & mount[4].bore: tap_depth_ratio 2 <= 3 (M5x0.8)\n"
    "45 checks, 0 failed\n";

}  // namespace

CAD_TEST(arguments) {
  {
    const std::optional<c::CheckOptions> o = parse(Args{"b.part"});
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "b.part" && o->rules.empty() && !o->all);
  }
  {
    const std::optional<c::CheckOptions> o = parse(Args{"--all", "--rules", "-shop.rules", "--", "--all"});
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "--all" && o->rules == "-shop.rules" && o->all);
  }
  CAD_CHECK(refusal(Args{}) == "no input file");
  CAD_CHECK(refusal(Args{"--all"}) == "no input file");
  CAD_CHECK(refusal(Args{"a", "b"}) == "more than one input file");
  CAD_CHECK(refusal(Args{"a", "--rules"}) == "option '--rules' needs a file name");
  CAD_CHECK(refusal(Args{"--rules", "x", "a", "--rules", "y"}) == "option '--rules' given twice");
  CAD_CHECK(refusal(Args{"a", "-v"}) == "unknown option '-v'");
  CAD_CHECK(refusal(Args{"-", "a"}) == "unknown option '-'");
}

CAD_TEST(bracket) {
  const c::CheckRun quiet = c::run_check(spec(""), opts(false), nullptr);
  CAD_CHECK(quiet.status == 0 && quiet.out == "45 checks, 0 failed\n" && quiet.err.empty());
  const c::CheckRun all = c::run_check(spec(""), opts(true), nullptr);
  CAD_CHECK(all.status == 0 && all.out == kAll && all.err.empty());
}

CAD_TEST(spec_tool) {
  const c::CheckRun r = c::run_check(spec("    tool \"1/4in endmill\" { diameter 6.35mm; reach 25mm }\n"), opts(false), nullptr);
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out ==
            "FAIL cable_slot.corner[+X-Y]: corner_radius 3 < 3.175 (tool \"1/4in endmill\")\n"
            "FAIL cable_slot.corner[+X+Y]: corner_radius 3 < 3.175 (tool \"1/4in endmill\")\n"
            "FAIL cable_slot.corner[-X+Y]: corner_radius 3 < 3.175 (tool \"1/4in endmill\")\n"
            "FAIL cable_slot.corner[-X-Y]: corner_radius 3 < 3.175 (tool \"1/4in endmill\")\n"
            "45 checks, 4 failed\n");
}

CAD_TEST(rule_file) {
  c::CheckOptions o = opts(false);
  o.rules = "shop.rules";
  const std::string floors = "rules mill_3axis {\n  rule min_floor = 12mm\n}\n";
  const c::CheckRun r = c::run_check(spec(""), o, &floors);
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out ==
            "FAIL cable_slot.floor: floor_thickness 11 < 12 (min_floor)\n"
            "FAIL mount[1].floor: floor_thickness 9 < 12 (min_floor)\n"
            "FAIL mount[2].floor: floor_thickness 9 < 12 (min_floor)\n"
            "FAIL mount[3].floor: floor_thickness 9 < 12 (min_floor)\n"
            "FAIL mount[4].floor: floor_thickness 9 < 12 (min_floor)\n"
            "45 checks, 5 failed\n");
  // The part's own rule wins over the file's.
  const c::CheckRun p = c::run_check(spec("    rule min_floor = 5mm\n"), o, &floors);
  CAD_CHECK(p.status == 0 && p.out == "45 checks, 0 failed\n");
  // An error in the rule file names the rule file.
  const std::string bad = "rules mill_3axis {\n  tool \"t\" { diameter 3 }\n}\n";
  const c::CheckRun e = c::run_check(spec(""), o, &bad);
  CAD_CHECK(e.status == 2 && e.out.empty() && e.err == "shop.rules:2:3: error: rule: tool_value: missing\n");
  const std::string unparsable = "rules mill_3axis {\n";
  const c::CheckRun u = c::run_check(spec(""), o, &unparsable);
  CAD_CHECK(u.status == 2 && u.out.empty() && u.err == "shop.rules:2:1: error: expected '}'\n");
}

CAD_TEST(cannot_check) {
  {
    const c::CheckRun r = c::run_check("part {\n", opts(false), nullptr);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "bracket.part:2:1: error: expected '}'\n");
  }
  {
    const c::CheckRun r = c::run_check("assembly \"a\" {\n}\n", opts(false), nullptr);
    CAD_CHECK(r.status == 2 && r.err == "bracket.part:1:1: error: not a part: cad check checks `part` files\n");
  }
  {
    const c::CheckRun r = c::run_check("part \"p\" {\n}\n", opts(false), nullptr);
    CAD_CHECK(r.status == 2 && r.err == "bracket.part:1:1: error: units: missing\n");
  }
  {
    const c::CheckRun r = c::run_check(spec("    rule min_walls = 2\n"), opts(true), nullptr);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "bracket.part:6:10: error: rule: unknown_rule\n");
  }
  {
    const c::CheckRun r = c::run_check(spec("    rule min_wall = 0\n"), opts(true), nullptr);
    CAD_CHECK(r.status == 2 && r.err == "bracket.part:6:21: error: rule: not_positive\n");
  }
  {
    const c::CheckRun r = c::run_check(spec("    rule min_wall\n"), opts(true), nullptr);
    CAD_CHECK(r.status == 2 && r.err == "bracket.part:6:5: error: rule: bad_rule\n");
  }
}
