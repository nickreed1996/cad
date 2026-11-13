// report_test.cpp — acceptance tests for T-160: number_text, is_upper_limit, result_line and
// report_text in cad/check/report.hpp (docs/algorithms/checks.md, "Output").
//
// - numbers: at most three decimals, no trailing zeros, no "-0";
// - lower limits (radius, thickness: measured >= required) and upper limits (ratios, reach: measured
//   <= required), passing and failing, with one or two entities and with or without a note;
// - SPEC §5.5's example line;
// - the report: every line, or failures only, then the count line.
#include "cad/check/report.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/check/result.hpp"

namespace ck = cad::check;

CAD_TEST(numbers) {
  CAD_CHECK(ck::number_text(3.0) == "3" && ck::number_text(3.175) == "3.175" && ck::number_text(8.0 / 3.0) == "2.667");
  CAD_CHECK(ck::number_text(0.0) == "0" && ck::number_text(-0.0) == "0" && ck::number_text(-0.0001) == "0");
  CAD_CHECK(ck::number_text(12.5) == "12.5" && ck::number_text(100.0) == "100" && ck::number_text(0.05) == "0.05");
  CAD_CHECK(ck::number_text(-2.25) == "-2.25" && ck::number_text(7.91290212) == "7.913" && ck::number_text(0.0005) == "0.001");
}

CAD_TEST(limits) {
  for (const char* r : {"corner_depth_ratio", "drill_depth_ratio", "tap_depth_ratio", "tool_reach"})
    CAD_CHECK(ck::is_upper_limit(r));
  for (const char* r : {"corner_radius", "floor_thickness", "wall_thickness", "mesh", ""}) CAD_CHECK(!ck::is_upper_limit(r));
}

CAD_TEST(lines) {
  CAD_CHECK(ck::result_line({"corner_radius", {"cable_slot.corner[+X+Y]"}, 3.0, 3.175, false, "tool \"1/4in endmill\""}) ==
            "FAIL cable_slot.corner[+X+Y]: corner_radius 3 < 3.175 (tool \"1/4in endmill\")");
  CAD_CHECK(ck::result_line({"floor_thickness", {"cable_slot.floor"}, 11.0, 1.0, true, "min_floor"}) ==
            "ok   cable_slot.floor: floor_thickness 11 >= 1 (min_floor)");
  CAD_CHECK(ck::result_line({"corner_depth_ratio", {"a.corner[+X+Y]"}, 8.0 / 3.0, 8.0, true, "max_depth_to_radius"}) ==
            "ok   a.corner[+X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)");
  CAD_CHECK(ck::result_line({"tap_depth_ratio", {"m[1].bore", "m[2].bore"}, 3.1, 3.0, false, "M10x1.5"}) ==
            "FAIL m[1].bore & m[2].bore: tap_depth_ratio 3.1 > 3 (M10x1.5)");
  CAD_CHECK(ck::result_line({"corner_radius", {"s.wall[+X]", "s.wall[-Y]"}, 0.0, 1.5, false, ""}) ==
            "FAIL s.wall[+X] & s.wall[-Y]: corner_radius 0 < 1.5");
  CAD_CHECK(ck::result_line({"tool_reach", {"x"}, 8.0, 7.5, false, "no tool reaches"}) ==
            "FAIL x: tool_reach 8 > 7.5 (no tool reaches)");
}

CAD_TEST(report) {
  const std::vector<ck::CheckResult> rs = {{"floor_thickness", {"a.floor"}, 11.0, 1.0, true, "min_floor"},
                                           {"corner_radius", {"a.corner[+X+Y]"}, 3.0, 3.175, false, "t"},
                                           {"wall_thickness", {"a.wall[-Y]"}, 24.0, 1.0, true, "min_wall"}};
  CAD_CHECK(ck::report_text(rs, false) ==
            "ok   a.floor: floor_thickness 11 >= 1 (min_floor)\n"
            "FAIL a.corner[+X+Y]: corner_radius 3 < 3.175 (t)\n"
            "ok   a.wall[-Y]: wall_thickness 24 >= 1 (min_wall)\n"
            "3 checks, 1 failed\n");
  CAD_CHECK(ck::report_text(rs, true) == "FAIL a.corner[+X+Y]: corner_radius 3 < 3.175 (t)\n3 checks, 1 failed\n");
  CAD_CHECK(ck::report_text(std::vector<ck::CheckResult>{}, false) == "0 checks, 0 failed\n");
}
