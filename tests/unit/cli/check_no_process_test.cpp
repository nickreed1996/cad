// check_no_process_test.cpp — acceptance tests for T-248: `cad check` on a part that declares no
// process says that the manufacturing checks were not run (D-016), rather than printing a bare
// "0 checks, 0 failed" that reads as "all clear" (cad/cli/check_cmd.hpp, run_check).
//
// - a part with no process: the notice line, then the count line, status 0 — with and without
//   --all, and whatever the part would fail with a process;
// - the same part with a process: no notice, the failures, status 1;
// - a rule file given for a part with no process: read (its errors are reported, status 2) but
//   nothing is checked;
// - a build error of a part with no process is still the build's error.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>

namespace c = cad::cli;

namespace {

const char* const kNotice = "no process: manufacturing checks not run\n";

// An extruded plate with a pocket whose corners are sharper than the default tool allows and a
// drilled hole that is not a standard size. `process` goes after the units line; with one, the part
// starts from the stock and the extrude is left out.
std::string source(bool process) {
  std::string s = "part \"plate\" {\n  units mm\n";
  if (process)
    s += "  process mill_3axis { stock block(100, 60, 20) }\n";
  else
    s += "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n";
  s += "  setup top { access +Z }\n"
       "  op pocket \"slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
       "    depth 8\n    corner_radius 1\n  }\n"
       "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 5.05\n    depth 10\n"
       "    pattern grid(origin: (10, 10), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
  return s;
}

c::CheckOptions options(bool all) {
  c::CheckOptions o;
  o.file = "plate.part";
  o.all = all;
  return o;
}

}  // namespace

CAD_TEST(no_process) {
  for (const bool all : {false, true}) {
    const c::CheckRun r = c::run_check(source(false), options(all), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty());
    CAD_CHECK(r.out == std::string(kNotice) + "0 checks, 0 failed\n");
  }
}

CAD_TEST(with_a_process) {
  const c::CheckRun r = c::run_check(source(true), options(false), nullptr);
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out.find("no process") == std::string::npos);
  CAD_CHECK(r.out.find("FAIL m.bore: drill_size 5.05 != 5.1 (not standard)\n") != std::string::npos);
  CAD_CHECK(r.out.find("corner_radius") != std::string::npos);
  CAD_CHECK(r.out.rfind("0 checks, 0 failed\n") == std::string::npos);
  // --all: still no notice, and the passing lines too.
  const c::CheckRun a = c::run_check(source(true), options(true), nullptr);
  CAD_CHECK(a.status == 1 && a.out.find("no process") == std::string::npos && a.out.find("ok   ") != std::string::npos);
}

CAD_TEST(a_rule_file_without_a_process) {
  c::CheckOptions o = options(false);
  o.rules = "shop.rules";
  {  // a good rule file changes nothing: there is still no process to check against
    const std::string rules = "rules mill_3axis {\n  units mm\n  rule min_wall = 2.5\n}\n";
    const c::CheckRun r = c::run_check(source(false), o, &rules);
    CAD_CHECK(r.status == 0 && r.err.empty() && r.out == std::string(kNotice) + "0 checks, 0 failed\n");
  }
  {  // a bad one is still an error, and nothing else is printed
    const std::string rules = "rules mill_3axis {\n  rule min_floor = 0\n}\n";
    const c::CheckRun r = c::run_check(source(false), o, &rules);
    CAD_CHECK(r.status == 2 && r.out.empty());
    CAD_CHECK(r.err.rfind("shop.rules:2:", 0) == 0 && r.err.find("error: rule: ") != std::string::npos);
    CAD_CHECK(r.err.find("no process") == std::string::npos);
  }
}

CAD_TEST(a_build_error_without_a_process) {
  // No process and no extrude: the build's own message, not the notice.
  const c::CheckRun r = c::run_check("part \"p\" {\n  units mm\n  setup top { access +Z }\n}\n", options(false), nullptr);
  CAD_CHECK(r.status == 2 && r.out.empty());
  CAD_CHECK(r.err.rfind("plate.part:1:1: error: no process: the part needs", 0) == 0);
  CAD_CHECK(r.err.find("manufacturing checks not run") == std::string::npos);
}
