// report_tap_test.cpp — acceptance tests for T-268: the report line of a `tap_size` result (D-018;
// cad/check/report.hpp). The result says whether a hole's thread is in the project tap table; its
// note carries the thread and the verdict, and the line prints the note in place of numbers.
//
// - is_named_value: "tap_size" only, exact spelling;
// - result_line: "<ok|FAIL> <entities>: tap_size <note>", no numbers, no operator, no parentheses;
//   an empty note ends the line at the rule; measured and required play no part;
// - every other rule prints as before; report_text prints and counts these lines.
#include "cad/check/report.hpp"
#include "cad_test.hpp"

#include <limits>
#include <string>
#include <vector>

#include "cad/check/result.hpp"

namespace ck = cad::check;

namespace {

ck::CheckResult result(std::string rule, std::vector<std::string> entities, double measured, double required,
                       bool ok, std::string note) {
  ck::CheckResult r;
  r.rule = std::move(rule);
  r.entities = std::move(entities);
  r.measured = measured;
  r.required = required;
  r.ok = ok;
  r.note = std::move(note);
  return r;
}

}  // namespace

CAD_TEST(which_rules_print_a_name) {
  CAD_CHECK(ck::is_named_value("tap_size"));
  CAD_CHECK(!ck::is_named_value("drill_size") && !ck::is_named_value("tap_depth_ratio") &&
            !ck::is_named_value("Tap_size") && !ck::is_named_value("tap_size ") && !ck::is_named_value("tap_siz") &&
            !ck::is_named_value("") && !ck::is_named_value("min_wall"));
  // The other two classifications do not take it.
  CAD_CHECK(!ck::is_listed_size("tap_size") && !ck::is_upper_limit("tap_size"));
  CAD_CHECK(ck::is_listed_size("drill_size") && ck::is_upper_limit("tap_depth_ratio"));
}

CAD_TEST(the_line) {
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, 5.0, 5.0, true, "M5x0.8 in project table")) ==
            "ok   m.bore: tap_size M5x0.8 in project table");
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, 10.0, 10.0, false, "M10x1.25 not in project table")) ==
            "FAIL m.bore: tap_size M10x1.25 not in project table");
  // Several entities, as for every rule.
  CAD_CHECK(ck::result_line(result("tap_size", {"b[1].bore", "b[2].bore", "b[3].bore"}, 6.0, 6.0, false,
                                   "M6x1 not in project table")) ==
            "FAIL b[1].bore & b[2].bore & b[3].bore: tap_size M6x1 not in project table");
  // The numbers are not printed, whatever they are, and ok alone picks the first column.
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, 1.0, 99.0, true, "n")) == "ok   m.bore: tap_size n");
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, 99.0, 1.0, false, "n")) == "FAIL m.bore: tap_size n");
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::infinity(), true, "n")) == "ok   m.bore: tap_size n");
  // An empty note: the line ends at the rule, with no space after it.
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, 5.0, 5.0, true, "")) == "ok   m.bore: tap_size");
  // The note is printed as it is: parentheses in it are its own.
  CAD_CHECK(ck::result_line(result("tap_size", {"m.bore"}, 5.0, 5.0, true, "(x)")) == "ok   m.bore: tap_size (x)");
}

CAD_TEST(other_rules_are_unchanged) {
  CAD_CHECK(ck::result_line(result("tap_depth_ratio", {"m.bore"}, 2.0, 3.0, true, "M5x0.8")) ==
            "ok   m.bore: tap_depth_ratio 2 <= 3 (M5x0.8)");
  CAD_CHECK(ck::result_line(result("tap_depth_ratio", {"m.bore"}, 4.0, 3.0, false, "M5x0.8")) ==
            "FAIL m.bore: tap_depth_ratio 4 > 3 (M5x0.8)");
  CAD_CHECK(ck::result_line(result("drill_size", {"m.bore"}, 5.05, 5.0, false, "not standard")) ==
            "FAIL m.bore: drill_size 5.05 != 5 (not standard)");
  CAD_CHECK(ck::result_line(result("drill_size", {"m.bore"}, 5.0, 5.0, true, "project table")) ==
            "ok   m.bore: drill_size 5 = 5 (project table)");
  CAD_CHECK(ck::result_line(result("min_wall", {"a.side[+X]", "b.side[-X]"}, 0.5, 1.0, false, "")) ==
            "FAIL a.side[+X] & b.side[-X]: min_wall 0.5 < 1");
  CAD_CHECK(ck::result_line(result("min_wall", {"a.side[+X]"}, 2.0, 1.0, true, "note")) ==
            "ok   a.side[+X]: min_wall 2 >= 1 (note)");
}

CAD_TEST(the_report) {
  const std::vector<ck::CheckResult> rs = {
      result("tap_depth_ratio", {"m.bore"}, 2.0, 3.0, true, "M5x0.8"),
      result("tap_size", {"m.bore"}, 5.0, 5.0, true, "M5x0.8 in project table"),
      result("tap_depth_ratio", {"n.bore"}, 1.0, 3.0, true, "M10x1.25"),
      result("tap_size", {"n.bore"}, 10.0, 10.0, false, "M10x1.25 not in project table"),
  };
  CAD_CHECK(ck::report_text(rs, false) ==
            "ok   m.bore: tap_depth_ratio 2 <= 3 (M5x0.8)\n"
            "ok   m.bore: tap_size M5x0.8 in project table\n"
            "ok   n.bore: tap_depth_ratio 1 <= 3 (M10x1.25)\n"
            "FAIL n.bore: tap_size M10x1.25 not in project table\n"
            "4 checks, 1 failed\n");
  CAD_CHECK(ck::report_text(rs, true) == "FAIL n.bore: tap_size M10x1.25 not in project table\n4 checks, 1 failed\n");
}
