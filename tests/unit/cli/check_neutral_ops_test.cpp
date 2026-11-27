// check_neutral_ops_test.cpp — acceptance tests for T-367: `cad check` says which ops of a part with
// a process have no process assigned (cad/cli/check_cmd.hpp: detail::no_process_lines, run_check;
// SPEC §4.1.1, D-049).
//
// - one `warn` line per process-neutral op, in the order of the ops, with the op's kind and its
//   name as written; a process-native op gives none;
// - run_check prints them before the results, with and without --all; they are warnings: the status
//   and the count line are what they would be without them;
// - a part with no process gets its own notice and no `warn` line.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>
#include <vector>

#include "cad/model/op_list.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

m::OpRecord rec(m::OpKind kind, const char* name, bool pattern = false, std::uint32_t first = 0, std::uint32_t last = 0) {
  m::OpRecord r;
  r.kind = kind;
  r.name = name;
  r.pattern = pattern;
  r.first = first;
  r.last = last;
  return r;
}

c::CheckOptions options(bool all) {
  c::CheckOptions o;
  o.file = "plate.part";
  o.all = all;
  return o;
}

// A block 100 x 60 x 20 with a 5 mm hole (which passes every check), then `rest`.
std::string plate(std::string_view rest) {
  return "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

const char* kChamfer = "  op chamfer \"lead\" {\n    edge m.bore & stock.top\n    size 0.5\n  }\n";
const char* kBreak = "  op edge_break \"deburr\" {\n    setup top\n    edge stock.top & stock.side[-Y]\n    size 0.5\n  }\n";
const char* kChamfer2 = "  op chamfer \"corner\" {\n    edge stock.side[+X] & stock.side[+Y]\n    size 2\n  }\n";

}  // namespace

CAD_TEST(the_lines) {
  CAD_CHECK(c::detail::no_process_lines({}).empty());
  const std::vector<m::OpRecord> native = {rec(m::OpKind::face_mill, "a"), rec(m::OpKind::pocket, "b"),
                                           rec(m::OpKind::contour, "c"), rec(m::OpKind::slot, "d"),
                                           rec(m::OpKind::hole, "e", true, 1, 4), rec(m::OpKind::edge_break, "f")};
  CAD_CHECK(c::detail::no_process_lines(native).empty());
  const std::vector<m::OpRecord> neutral = {
      rec(m::OpKind::extrude, "body"), rec(m::OpKind::revolve, "shaft"), rec(m::OpKind::sweep, "s"),
      rec(m::OpKind::loft, "l"),       rec(m::OpKind::shell, "sh"),      rec(m::OpKind::fillet, "soft"),
      rec(m::OpKind::chamfer, "lead"), rec(m::OpKind::boolean, "cut"),   rec(m::OpKind::mirror, "m_1")};
  CAD_CHECK(c::detail::no_process_lines(neutral) ==
            "warn op extrude \"body\": no process assigned\n"
            "warn op revolve \"shaft\": no process assigned\n"
            "warn op sweep \"s\": no process assigned\n"
            "warn op loft \"l\": no process assigned\n"
            "warn op shell \"sh\": no process assigned\n"
            "warn op fillet \"soft\": no process assigned\n"
            "warn op chamfer \"lead\": no process assigned\n"
            "warn op boolean \"cut\": no process assigned\n"
            "warn op mirror \"m_1\": no process assigned\n");
  // In the order given, native ops left out; a patterned name is written with its range.
  const std::vector<m::OpRecord> mixed = {rec(m::OpKind::chamfer, "z"), rec(m::OpKind::hole, "h"),
                                          rec(m::OpKind::fillet, "a", true, 2, 5), rec(m::OpKind::pocket, "p"),
                                          rec(m::OpKind::chamfer, "z")};
  CAD_CHECK(c::detail::no_process_lines(mixed) ==
            "warn op chamfer \"z\": no process assigned\n"
            "warn op fillet \"a[2..5]\": no process assigned\n"
            "warn op chamfer \"z\": no process assigned\n");
}

CAD_TEST(cad_check_prints_them_first) {
  const c::CheckRun plain = c::run_check(plate(""), options(false), nullptr);
  CAD_REQUIRE(plain.status == 0 && plain.err.empty());
  CAD_CHECK(plain.out.find("warn") == std::string::npos);
  const c::CheckRun plain_all = c::run_check(plate(""), options(true), nullptr);

  const std::string w1 = "warn op chamfer \"lead\": no process assigned\n";
  const std::string w2 = "warn op chamfer \"corner\": no process assigned\n";
  // A native op between two neutral ones gives no line; the two lines come in op order.
  const std::string src = plate(std::string(kChamfer) + kBreak + kChamfer2);
  const c::CheckRun r = c::run_check(src, options(false), nullptr);
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out.starts_with(w1 + w2));
  CAD_CHECK(r.out.find("warn", w1.size() + w2.size()) == std::string::npos);
  // They are warnings: the rest of the report is the report, ending in its count line, and the
  // status is 0.
  const std::string rest = r.out.substr(w1.size() + w2.size());
  CAD_CHECK(rest.ends_with(" failed\n") && rest.find(", 0 failed\n") != std::string::npos);
  // With --all the lines are the same and still first.
  const c::CheckRun a = c::run_check(src, options(true), nullptr);
  CAD_CHECK(a.status == 0 && a.out.starts_with(w1 + w2 + "ok   "));
  CAD_CHECK(a.out.size() > r.out.size());
  // Only the chamfer: the lines after it are exactly the report of the part without --all.
  const c::CheckRun one = c::run_check(plate(kChamfer), options(false), nullptr);
  CAD_CHECK(one.status == 0 && one.out.starts_with(w1) && one.out.find("warn", w1.size()) == std::string::npos);
  CAD_CHECK(plain_all.out.find("warn") == std::string::npos);
}

CAD_TEST(a_failing_part_still_fails) {
  // A hole 5.05 across fails the drill size check; the warning changes neither the status nor the
  // failure's line.
  const std::string bad =
      "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
      "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 5.05\n    depth 10\n"
      "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
  const c::CheckRun without = c::run_check(bad + "}\n", options(false), nullptr);
  const c::CheckRun with = c::run_check(bad + kChamfer2 + "}\n", options(false), nullptr);
  CAD_REQUIRE(without.status == 1 && with.status == 1);
  CAD_CHECK(with.out.starts_with("warn op chamfer \"corner\": no process assigned\nFAIL "));
  CAD_CHECK(without.out.starts_with("FAIL "));
}

CAD_TEST(no_process_no_warning) {
  // Every op of a part with no process is "unassigned": the one notice says so, no line per op.
  const std::string src =
      "part \"plate\" {\n  units mm\n"
      "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n"
      "  op chamfer \"corner\" {\n    edge body.side[+X] & body.side[+Y]\n    size 2\n  }\n}\n";
  for (const bool all : {false, true}) {
    const c::CheckRun r = c::run_check(src, options(all), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty() && r.out == "no process: manufacturing checks not run\n0 checks, 0 failed\n");
  }
}
