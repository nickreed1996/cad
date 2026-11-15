// check_diff_test.cpp — acceptance tests for T-176: check_diff and check_diff_text in
// cad/cli/check_diff.hpp, the checks level of the diff (SPEC §7.1: which rule results changed).
//
// - check_diff: results matched by rule and entities (the whole list, in order), each new result used
//   once; a result only in the old run removed, only in the new run added (after the old ones, in new
//   order); a matched pair changed when ok, measured or required (beyond tol) or the note differ;
//   repeated keys matched in order;
// - check_diff_text: "- " / "+ " + result_line for removed and added; "~ " + entities + rule + the
//   measured values with the arrow + ok/FAIL, and "(fixed)" / "(broken)" when ok flipped.
#include "cad/cli/check_diff.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

namespace c = cad::cli;
using cad::check::CheckResult;
using K = c::CheckChangeKind;

namespace {

CheckResult res(std::string rule, std::vector<std::string> entities, double measured, double required, bool ok,
                std::string note) {
  CheckResult r;
  r.rule = std::move(rule);
  r.entities = std::move(entities);
  r.measured = measured;
  r.required = required;
  r.ok = ok;
  r.note = std::move(note);
  return r;
}

const double kTol = 1e-9;

}  // namespace

CAD_TEST(matching) {
  const std::vector<CheckResult> a = {
      res("floor_thickness", {"cable_slot.floor"}, 11, 1, true, "min_floor"),
      res("corner_radius", {"cable_slot.corner[+X+Y]"}, 3, 1.5, true, "min_tool_diameter"),
      res("wall_thickness", {"mount[4].bore"}, 7.913, 1, true, "min_wall"),
      res("tap_depth_ratio", {"mount[1].bore", "mount[2].bore"}, 2, 3, true, "M5x0.8"),
  };
  const std::vector<CheckResult> b = {
      res("tap_depth_ratio", {"mount[2].bore", "mount[1].bore"}, 2, 3, true, "M5x0.8"),  // other order: other key
      res("corner_radius", {"cable_slot.corner[+X+Y]"}, 3, 3.175, false, "tool \"1/4in endmill\""),
      res("floor_thickness", {"cable_slot.floor"}, 9, 1, true, "min_floor"),
      res("wall_thickness", {"mount[4].bore"}, 7.913 + 1e-12, 1, true, "min_wall"),  // within tol
  };
  const std::vector<c::CheckChange> ch = c::check_diff(a, b, kTol);
  CAD_REQUIRE(ch.size() == 4);
  CAD_CHECK(ch[0].kind == K::changed && ch[0].old_result.rule == "floor_thickness" && ch[0].new_result.measured > 8.9);
  CAD_CHECK(ch[1].kind == K::changed && ch[1].old_result.rule == "corner_radius" && !ch[1].new_result.ok);
  CAD_CHECK(ch[2].kind == K::removed && ch[2].old_result.entities.size() == 2 &&
            ch[2].old_result.entities[0] == "mount[1].bore");
  CAD_CHECK(ch[3].kind == K::added && ch[3].new_result.entities[0] == "mount[2].bore");
  CAD_CHECK(c::check_diff(a, a, kTol).empty());
  CAD_CHECK(c::check_diff({}, {}, kTol).empty());
}

CAD_TEST(changed_fields) {
  const CheckResult base = res("floor_thickness", {"f"}, 5, 1, true, "min_floor");
  CheckResult r = base;
  r.required = 2;
  CAD_CHECK(c::check_diff(std::vector<CheckResult>{base}, std::vector<CheckResult>{r}, kTol).size() == 1);
  r = base;
  r.note = "other";
  CAD_CHECK(c::check_diff(std::vector<CheckResult>{base}, std::vector<CheckResult>{r}, kTol).size() == 1);
  r = base;
  r.ok = false;
  CAD_CHECK(c::check_diff(std::vector<CheckResult>{base}, std::vector<CheckResult>{r}, kTol).size() == 1);
  r = base;
  r.measured = 5.0005;
  CAD_CHECK(c::check_diff(std::vector<CheckResult>{base}, std::vector<CheckResult>{r}, 1e-3).empty());
  CAD_CHECK(c::check_diff(std::vector<CheckResult>{base}, std::vector<CheckResult>{r}, 1e-4).size() == 1);
  r = base;
  r.required = 1.0005;
  CAD_CHECK(c::check_diff(std::vector<CheckResult>{base}, std::vector<CheckResult>{r}, 1e-3).empty());
}

CAD_TEST(repeated_keys) {
  const std::vector<CheckResult> a = {res("r", {"x"}, 1, 0, true, ""), res("r", {"x"}, 2, 0, true, "")};
  const std::vector<CheckResult> b = {res("r", {"x"}, 1, 0, true, ""), res("r", {"x"}, 2, 0, true, ""),
                                      res("r", {"x"}, 3, 0, true, "")};
  std::vector<c::CheckChange> ch = c::check_diff(a, b, kTol);
  CAD_REQUIRE(ch.size() == 1);
  CAD_CHECK(ch[0].kind == K::added && ch[0].new_result.measured > 2.5);
  ch = c::check_diff(b, a, kTol);
  CAD_REQUIRE(ch.size() == 1);
  CAD_CHECK(ch[0].kind == K::removed && ch[0].old_result.measured > 2.5);
}

CAD_TEST(text) {
  std::vector<c::CheckChange> ch;
  CAD_CHECK(c::check_diff_text(ch).empty());
  c::CheckChange x;
  x.kind = K::changed;
  x.old_result = res("floor_thickness", {"cable_slot.floor"}, 11, 1, true, "min_floor");
  x.new_result = res("floor_thickness", {"cable_slot.floor"}, 9, 1, true, "min_floor");
  ch.push_back(x);
  x.old_result = res("corner_radius", {"cable_slot.corner[+X+Y]"}, 3, 1.5, true, "min_tool_diameter");
  x.new_result = res("corner_radius", {"cable_slot.corner[+X+Y]"}, 3, 3.175, false, "tool \"1/4in endmill\"");
  ch.push_back(x);
  x.old_result = res("wall_thickness", {"a", "b"}, 0.5, 1, false, "min_wall");
  x.new_result = res("wall_thickness", {"a", "b"}, 1.25, 1, true, "min_wall");
  ch.push_back(x);
  c::CheckChange rm;
  rm.kind = K::removed;
  rm.old_result = res("tap_depth_ratio", {"mount[1].bore", "mount[2].bore"}, 2, 3, true, "M5x0.8");
  ch.push_back(rm);
  c::CheckChange ad;
  ad.kind = K::added;
  ad.new_result = res("floor_thickness", {"vent.floor"}, 18, 1, true, "min_floor");
  ch.push_back(ad);
  CAD_CHECK(c::check_diff_text(ch) ==
            "~ cable_slot.floor: floor_thickness 11 \xE2\x86\x92 9 ok\n"
            "~ cable_slot.corner[+X+Y]: corner_radius 3 \xE2\x86\x92 3 FAIL (broken)\n"
            "~ a & b: wall_thickness 0.5 \xE2\x86\x92 1.25 ok (fixed)\n"
            "- ok   mount[1].bore & mount[2].bore: tap_depth_ratio 2 <= 3 (M5x0.8)\n"
            "+ ok   vent.floor: floor_thickness 18 >= 1 (min_floor)\n");
}
