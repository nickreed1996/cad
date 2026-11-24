// report_size_test.cpp — acceptance tests for T-245: `cad check` prints a drill_size result as an
// equality, with six decimals (cad/check/report.hpp: size_text, is_listed_size, result_line).
//
// - size_text: at most six decimals, no trailing zeros, no "-0";
// - is_listed_size: "drill_size" and nothing else;
// - a drill_size line: "=" when it passed and "!=" when it failed, both numbers through size_text,
//   so an inch size and a diameter a few microns off a table size are printed as they are;
// - every other rule's line is as it was, three decimals and an inequality;
// - the report with a drill_size line in it.
#include "cad/check/report.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/check/result.hpp"

namespace ck = cad::check;

CAD_TEST(size_numbers) {
  CAD_CHECK(ck::size_text(5.0) == "5" && ck::size_text(3.175) == "3.175" && ck::size_text(25.4 / 64.0) == "0.396875");
  CAD_CHECK(ck::size_text(5.0004) == "5.0004" && ck::size_text(8.0 / 3.0) == "2.666667" && ck::size_text(12.5) == "12.5");
  CAD_CHECK(ck::size_text(0.0) == "0" && ck::size_text(-0.0) == "0" && ck::size_text(-0.0000001) == "0");
  CAD_CHECK(ck::size_text(100.0) == "100" && ck::size_text(-2.25) == "-2.25" && ck::size_text(0.0000007) == "0.000001");
  CAD_CHECK(ck::size_text(7.9375) == "7.9375" && ck::size_text(1.0000004) == "1" && ck::size_text(10.10) == "10.1");
  // number_text is as it was.
  CAD_CHECK(ck::number_text(25.4 / 64.0) == "0.397" && ck::number_text(5.0004) == "5" && ck::number_text(3.175) == "3.175");
}

CAD_TEST(listed_sizes) {
  CAD_CHECK(ck::is_listed_size("drill_size"));
  for (const char* r : {"drill_depth_ratio", "tap_depth_ratio", "corner_radius", "tool_reach", "reach", "drill", "size",
                        "drill_sizes", "Drill_size", "thread_size", ""})
    CAD_CHECK(!ck::is_listed_size(r));
  // A listed size is not an upper limit, and the upper limits are as they were.
  CAD_CHECK(!ck::is_upper_limit("drill_size") && ck::is_upper_limit("drill_depth_ratio") && ck::is_upper_limit("tool_reach"));
}

CAD_TEST(size_lines) {
  CAD_CHECK(ck::result_line({"drill_size", {"m[1].bore", "m[2].bore"}, 5.0, 5.0, true, "metric"}) ==
            "ok   m[1].bore & m[2].bore: drill_size 5 = 5 (metric)");
  CAD_CHECK(ck::result_line({"drill_size", {"pin.bore"}, 3.175, 3.175, true, "inch"}) ==
            "ok   pin.bore: drill_size 3.175 = 3.175 (inch)");
  CAD_CHECK(ck::result_line({"drill_size", {"v.bore"}, 25.4 / 64.0 * 13.0, 25.4 / 64.0 * 13.0, true, "inch"}) ==
            "ok   v.bore: drill_size 5.159375 = 5.159375 (inch)");
  CAD_CHECK(ck::result_line({"drill_size", {"a.bore"}, 5.05, 5.0, false, "not standard"}) ==
            "FAIL a.bore: drill_size 5.05 != 5 (not standard)");
  // Four microns off: three decimals would print "5 != 5".
  CAD_CHECK(ck::result_line({"drill_size", {"a.bore"}, 5.0004, 5.0, false, "not standard"}) ==
            "FAIL a.bore: drill_size 5.0004 != 5 (not standard)");
  CAD_CHECK(ck::result_line({"drill_size", {"a.bore"}, 0.4, 25.4 / 64.0, false, "not standard"}) ==
            "FAIL a.bore: drill_size 0.4 != 0.396875 (not standard)");
  // ok decides the sign, not the numbers; no note and no entities.
  CAD_CHECK(ck::result_line({"drill_size", {}, 6.0, 6.0, false, ""}) == "FAIL : drill_size 6 != 6");
  CAD_CHECK(ck::result_line({"drill_size", {"b"}, 6.2, 6.0, true, ""}) == "ok   b: drill_size 6.2 = 6");
}

CAD_TEST(other_lines_unchanged) {
  CAD_CHECK(ck::result_line({"drill_depth_ratio", {"m[1].bore"}, 2.0004, 10.0, true, "max_drill_depth_ratio"}) ==
            "ok   m[1].bore: drill_depth_ratio 2 <= 10 (max_drill_depth_ratio)");
  CAD_CHECK(ck::result_line({"corner_radius", {"c"}, 25.4 / 64.0, 3.175, false, "t"}) == "FAIL c: corner_radius 0.397 < 3.175 (t)");
  CAD_CHECK(ck::result_line({"tap_depth_ratio", {"m"}, 3.1, 3.0, false, "M10x1.5"}) == "FAIL m: tap_depth_ratio 3.1 > 3 (M10x1.5)");
  CAD_CHECK(ck::result_line({"floor_thickness", {"f"}, 11.0, 1.0, true, "min_floor"}) == "ok   f: floor_thickness 11 >= 1 (min_floor)");
  CAD_CHECK(ck::result_line({"drill_sizes", {"f"}, 5.0004, 5.0, true, ""}) == "ok   f: drill_sizes 5 >= 5");
}

CAD_TEST(report_with_sizes) {
  const std::vector<ck::CheckResult> rs = {{"drill_depth_ratio", {"m.bore"}, 2.0, 10.0, true, "max_drill_depth_ratio"},
                                           {"drill_size", {"m.bore"}, 5.0, 5.0, true, "metric"},
                                           {"drill_depth_ratio", {"n.bore"}, 12.0, 10.0, false, "max_drill_depth_ratio"},
                                           {"drill_size", {"n.bore"}, 3.33, 3.3, false, "not standard"}};
  CAD_CHECK(ck::report_text(rs, false) ==
            "ok   m.bore: drill_depth_ratio 2 <= 10 (max_drill_depth_ratio)\n"
            "ok   m.bore: drill_size 5 = 5 (metric)\n"
            "FAIL n.bore: drill_depth_ratio 12 > 10 (max_drill_depth_ratio)\n"
            "FAIL n.bore: drill_size 3.33 != 3.3 (not standard)\n"
            "4 checks, 2 failed\n");
  CAD_CHECK(ck::report_text(rs, true) ==
            "FAIL n.bore: drill_depth_ratio 12 > 10 (max_drill_depth_ratio)\n"
            "FAIL n.bore: drill_size 3.33 != 3.3 (not standard)\n"
            "4 checks, 2 failed\n");
}
