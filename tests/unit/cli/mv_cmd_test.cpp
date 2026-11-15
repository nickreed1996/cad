// mv_cmd_test.cpp — acceptance tests for T-187: parse_mv_args and rename_op in cad/cli/mv_cmd.hpp,
// the decisions of `cad mv FILE OLD NEW` (SPEC §3.5, D-013, docs/algorithms/rename.md).
//
// - rename_op on SPEC §0's bracket: the op name's base replaced (the pattern kept), `was "<old>"` as
//   the block's first line at the op's indent plus two, nothing else changed, the result builds with
//   the new face names; a one-line block (` was "<old>";` after the '{'); a '{' followed by a comment;
//   a second rename (newest `was` first); an op at column 1;
// - refusals: does not parse, not a part, no op with that base, an invalid new name, the same name,
//   a name another op has — each with its line and no text;
// - parse_mv_args: three operands, "--", options, counts.
#include "cad/cli/mv_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_cmd.hpp"
#include "cad/cli/build_run.hpp"

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

const std::string kSpec =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  material \"6061-T6\"\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "\n"
    "  setup top { access +Z }\n"
    "\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket    \"cable_slot\" {\n"
    "    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n"
    "    corner_radius 3        # >= 6mm endmill radius; checked by mill_3axis rules\n"
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"
    "    setup top\n"
    "    type tapped \"M5x0.8\"\n"
    "    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
    "  }\n"
    "}\n";

std::string replaced(std::string s, const std::string& from, const std::string& to) {
  const std::size_t at = s.find(from);
  CAD_CHECK(at != std::string::npos);
  if (at != std::string::npos) s.replace(at, from.size(), to);
  return s;
}

}  // namespace

CAD_TEST(bracket) {
  c::MvRun r = c::rename_op(kSpec, "bracket.part", "cable_slot", "wire_slot");
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == "renamed op pocket \"cable_slot\" to \"wire_slot\"\n");
  const std::string want =
      replaced(kSpec, "  op pocket    \"cable_slot\" {\n", "  op pocket    \"wire_slot\" {\n    was \"cable_slot\"\n");
  CAD_CHECK(r.text == want);
  // It still builds, with the faces named after the new name.
  c::BuildOptions names;
  names.names = true;
  const c::BuildRun b = c::run_build(r.text, "bracket.part", names);
  CAD_CHECK(b.status == 0 && b.out.find("\nwire_slot.floor\n") != std::string::npos &&
            b.out.find("cable_slot") == std::string::npos);

  r = c::rename_op(kSpec, "bracket.part", "mount", "hole_m5");
  CAD_CHECK(r.status == 0 && r.out == "renamed op hole \"mount[1..4]\" to \"hole_m5[1..4]\"\n");
  CAD_CHECK(r.text == replaced(kSpec, "  op hole \"mount[1..4]\" {\n", "  op hole \"hole_m5[1..4]\" {\n    was \"mount\"\n"));

  // A second rename: the newest record first.
  const c::MvRun again = c::rename_op(want, "bracket.part", "wire_slot", "cable_tray");
  CAD_CHECK(again.status == 0 && again.out == "renamed op pocket \"wire_slot\" to \"cable_tray\"\n");
  CAD_CHECK(again.text == replaced(kSpec, "  op pocket    \"cable_slot\" {\n",
                                   "  op pocket    \"cable_tray\" {\n    was \"wire_slot\"\n    was \"cable_slot\"\n"));
}

CAD_TEST(layouts) {
  const std::string one_line =
      "part \"p\" {\n  units mm\n  op face_mill \"f\" { setup top; depth 1 }\n  op pocket \"s\" {  # the slot\n"
      "    depth 2\n  }\n}\n";
  c::MvRun r = c::rename_op(one_line, "p.part", "f", "g");
  CAD_CHECK(r.status == 0 && r.out == "renamed op face_mill \"f\" to \"g\"\n");
  CAD_CHECK(r.text == replaced(one_line, "op face_mill \"f\" { setup top;", "op face_mill \"g\" { was \"f\"; setup top;"));
  r = c::rename_op(one_line, "p.part", "s", "slot2");
  CAD_CHECK(r.status == 0);
  CAD_CHECK(r.text == replaced(one_line, "  op pocket \"s\" {  # the slot\n", "  op pocket \"slot2\" {  # the slot\n    was \"s\"\n"));
  const std::string col1 = "part \"p\" {\nop pocket \"s\" {\n  depth 2\n}\n}\n";
  r = c::rename_op(col1, "p.part", "s", "t");
  CAD_CHECK(r.status == 0 && r.text == "part \"p\" {\nop pocket \"t\" {\n  was \"s\"\n  depth 2\n}\n}\n");
  const std::string last_line = "part \"p\" {\n  op pocket \"s\" {";  // does not parse: refused
  CAD_CHECK(c::rename_op(last_line, "p.part", "s", "t").status == 1);
}

CAD_TEST(refusals) {
  c::MvRun r = c::rename_op("part \"p\" {\n  units mm\n  process {\n}\n", "x.part", "a", "b");
  CAD_CHECK(r.status == 1 && r.text.empty() && r.out.empty() && r.err == "x.part:5:1: error: expected '}'\n");
  r = c::rename_op("assembly \"a\" {\n}\n", "a.asm", "a", "b");
  CAD_CHECK(r.status == 1 && r.err == "a.asm:1:1: error: not a part: cad mv renames the ops of `part` files\n");
  r = c::rename_op(kSpec, "b.part", "slot", "x");
  CAD_CHECK(r.status == 1 && r.text.empty() && r.err == "b.part: error: no op named 'slot'\n");
  r = c::rename_op(kSpec, "b.part", "mount[1..4]", "x");
  CAD_CHECK(r.status == 1 && r.err == "b.part: error: no op named 'mount[1..4]'\n");
  for (const char* bad : {"Wire", "1slot", "a-b", "stock", "", "a b", "x[1..2]"}) {
    r = c::rename_op(kSpec, "b.part", "cable_slot", bad);
    CAD_CHECK(r.status == 1 && r.text.empty() && r.err == "b.part: error: '" + std::string(bad) + "' is not a valid op name\n");
  }
  r = c::rename_op(kSpec, "b.part", "cable_slot", "cable_slot");
  CAD_CHECK(r.status == 1 && r.err == "b.part: error: the new name is the old name\n");
  r = c::rename_op(kSpec, "b.part", "cable_slot", "top_face");
  CAD_CHECK(r.status == 1 && r.err == "b.part: error: an op named 'top_face' already exists\n");
  r = c::rename_op(kSpec, "b.part", "cable_slot", "mount");
  CAD_CHECK(r.status == 1 && r.err == "b.part: error: an op named 'mount' already exists\n");
  r = c::rename_op(kSpec, "b.part", "cable_slot", "_2");
  CAD_CHECK(r.status == 0 && r.out == "renamed op pocket \"cable_slot\" to \"_2\"\n");
}

CAD_TEST(args) {
  std::string error = "untouched";
  std::optional<c::MvOptions> o = c::parse_mv_args(Args{"b.part", "cable_slot", "wire_slot"}, error);
  CAD_CHECK(o.has_value() && o->file == "b.part" && o->old_name == "cable_slot" && o->new_name == "wire_slot");
  o = c::parse_mv_args(Args{"--", "-b.part", "x", "y"}, error);
  CAD_CHECK(o.has_value() && o->file == "-b.part");
  CAD_CHECK(error == "untouched");
  CAD_CHECK(!c::parse_mv_args(Args{"b.part", "x"}, error).has_value());
  CAD_CHECK(error == "expected a file, the old name and the new name");
  CAD_CHECK(!c::parse_mv_args(Args{"a", "b", "c", "d"}, error).has_value());
  CAD_CHECK(error == "expected a file, the old name and the new name");
  CAD_CHECK(!c::parse_mv_args(Args{"-n", "a", "b", "c"}, error).has_value());
  CAD_CHECK(error == "unknown option '-n'");
}
