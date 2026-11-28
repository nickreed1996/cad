// check_sketch_cmd_test.cpp — acceptance tests for T-381: `cad check` prints the under-constrained
// warning lines of a part's sketches (cad/cli/check_cmd.hpp: run_check, step 5; SPEC §4.2.3, D-053).
//
// - the lines come before the results, after the "no process assigned" lines of a part with a
//   process and after the notice of a part without one, with and without --all;
// - they are warnings: the status and the rest of out are what they would be without them;
// - a fully constrained sketch gives no line; a sketch the build refuses still ends the run with
//   status 2 and nothing in out.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>

namespace c = cad::cli;

namespace {

c::CheckOptions options(bool all) {
  c::CheckOptions o;
  o.file = "plate.part";
  o.all = all;
  return o;
}

// A block 100 x 60 x 20 with a hole of diameter `dia` (5 passes every check, 5.05 fails the drill
// size check), then `rest`.
std::string plate(std::string_view rest, std::string_view dia = "5") {
  return "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter " + std::string(dia) + "\n    depth 10\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

// An extruded plate with no process, then `rest`.
std::string bare(std::string_view rest) {
  return "part \"plate\" {\n  units mm\n"
         "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n" +
         std::string(rest) + "}\n";
}

std::string sk(std::string_view name, std::string_view body) {
  return "  op sketch \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

// A rectangle without its last constraint (`vertical e4`): d may slide sideways.
const char* const kRect =
    "    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n    point d(3, 30)\n"
    "    line a b\n    line b c\n    line c d\n    line d a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    distance a b 40\n    distance b c 30\n";

const char* const kChamfer = "  op chamfer \"corner\" {\n    edge stock.side[+X] & stock.side[+Y]\n    size 2\n  }\n";

const std::string kOutline = "warn op sketch \"outline\": under-constrained: 1 degree of freedom: d.u\n";
const std::string kLoose = "warn op sketch \"loose\": under-constrained: 3 degrees of freedom: a.v, b.u, b.v\n";
const std::string kLooseBody = "    point a(0, 0)\n    point b(38, 5)\n    distance a b 40\n";
const std::string kNotice = "no process: manufacturing checks not run\n";

}  // namespace

CAD_TEST(lines_before_the_results) {
  for (const bool all : {false, true}) {
    const c::CheckRun plain = c::run_check(plate(""), options(all), nullptr);
    CAD_REQUIRE(plain.status == 0 && plain.err.empty() && plain.out.find("warn") == std::string::npos);
    // One line per under-constrained sketch, in file order, then the report unchanged.
    const c::CheckRun r = c::run_check(plate(sk("outline", kRect) + sk("loose", kLooseBody)), options(all), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty());
    CAD_CHECK(r.out == kOutline + kLoose + plain.out);
    // A sketch written before the hole is still a warning before the results.
    const std::string early =
        "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" +
        sk("loose", kLooseBody) +
        "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
        "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
    const c::CheckRun e = c::run_check(early, options(all), nullptr);
    CAD_CHECK(e.status == 0 && e.err.empty() && e.out == kLoose + plain.out);
    // A fully constrained sketch: no line at all.
    const c::CheckRun full = c::run_check(plate(sk("outline", std::string(kRect) + "    vertical e4\n")), options(all), nullptr);
    CAD_CHECK(full.status == 0 && full.out == plain.out);
  }
}

CAD_TEST(after_the_no_process_assigned_lines) {
  // The D-049 line comes first even when the sketch is written before the chamfer.
  const std::string w = "warn op chamfer \"corner\": no process assigned\n";
  for (const bool all : {false, true}) {
    const c::CheckRun plain = c::run_check(plate(""), options(all), nullptr);
    CAD_REQUIRE(plain.status == 0);
    const c::CheckRun chamfered = c::run_check(plate(kChamfer), options(all), nullptr);
    CAD_REQUIRE(chamfered.status == 0 && chamfered.out.starts_with(w));
    const std::string report = chamfered.out.substr(w.size());
    const c::CheckRun r = c::run_check(plate(sk("loose", kLooseBody) + kChamfer), options(all), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty() && r.out == w + kLoose + report);
    const c::CheckRun r2 = c::run_check(plate(std::string(kChamfer) + sk("loose", kLooseBody)), options(all), nullptr);
    CAD_CHECK(r2.out == w + kLoose + report);
  }
}

CAD_TEST(a_failing_part_still_fails) {
  const c::CheckRun without = c::run_check(plate("", "5.05"), options(false), nullptr);
  CAD_REQUIRE(without.status == 1 && without.out.starts_with("FAIL "));
  const c::CheckRun with = c::run_check(plate(sk("loose", kLooseBody), "5.05"), options(false), nullptr);
  CAD_CHECK(with.status == 1 && with.err.empty() && with.out == kLoose + without.out);
}

CAD_TEST(a_part_with_no_process) {
  // The notice first, then the sketch lines, then the report; status 0. Sketches before the
  // extrude and after it are both reported, in file order.
  for (const bool all : {false, true}) {
    const c::CheckRun plain = c::run_check(bare(""), options(all), nullptr);
    CAD_REQUIRE(plain.status == 0 && plain.out.starts_with(kNotice));
    const c::CheckRun r = c::run_check(bare(sk("loose", kLooseBody)), options(all), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty() && r.out == kNotice + kLoose + plain.out.substr(kNotice.size()));
    const std::string src =
        "part \"plate\" {\n  units mm\n" + sk("outline", kRect) +
        "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n" +
        sk("loose", kLooseBody) + "}\n";
    const c::CheckRun two = c::run_check(src, options(all), nullptr);
    CAD_CHECK(two.status == 0 && two.out == kNotice + kOutline + kLoose + plain.out.substr(kNotice.size()));
  }
}

CAD_TEST(units_and_params_reach_the_sketch) {
  // The part's `units in` and `param w` reach the sketch: it reads and solves (b moves to 2 * w
  // from a), with one coordinate left free, as check_sketch_test's case of the same sketch says.
  const std::string src =
      "part \"plate\" {\n  units in\n  param w = 2\n  process mill_3axis { stock block(4, 3, 1) }\n  setup top { access +Z }\n" +
      sk("s", "    point a(0, 0)\n    point b(w, 0)\n    fix a\n    distance a b 2 * w\n") + "}\n";
  const c::CheckRun r = c::run_check(src, options(false), nullptr);
  CAD_CHECK(r.status == 0 && r.err.empty() && r.out.starts_with("warn op sketch \"s\": under-constrained: 1 degree of freedom: b.v\n"));
  CAD_CHECK(r.out.find("warn", 1) == std::string::npos);
}

CAD_TEST(a_refused_sketch_ends_the_run) {
  // The build stops at the sketch's error: status 2, its line in err, out empty — no warning lines.
  const c::CheckRun r = c::run_check(plate(sk("loose", kLooseBody) + sk("bad", "    point a(0, 0)\n    fix z\n")),
                                     options(false), nullptr);
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err.starts_with("plate.part:"));
}
