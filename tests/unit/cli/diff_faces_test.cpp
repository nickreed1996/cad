// diff_faces_test.cpp — acceptance tests for T-175: `cad diff --faces`, the identity level of the
// diff (SPEC §7.1), in parse_diff_args and run_diff of cad/cli/diff_cmd.hpp.
//
// - parse_diff_args: "--faces" before files-only sets faces (repeatable, any position before "--");
//   after "--" it is a file; the git form is unchanged and never sets faces; the plain form without it
//   leaves faces false;
// - run_diff with faces: SPEC §0's bracket against itself (status 0, nothing printed), with the slot
//   2 mm deeper (status 1, "> cable_slot.floor moved -2 Z"), with a fourth op added (its faces
//   appeared) and removed (they disappeared); a side that does not parse, is not a part or
//   does not build: status 2 and its error line, old side first;
// - without faces, run_diff prints the source diff exactly as before.
#include "cad/cli/diff_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

std::string bracket(const std::string& slot_depth, const std::string& extra) {
  return "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth " + slot_depth + "\n    corner_radius 3\n  }\n"
         "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n" + extra + "}\n";
}

c::DiffInput input(std::string name, std::string text) {
  c::DiffInput in;
  in.name = std::move(name);
  in.text = std::move(text);
  return in;
}

c::DiffOptions faces() {
  c::DiffOptions o;
  o.faces = true;
  o.old_file = "old.part";
  o.new_file = "new.part";
  return o;
}

}  // namespace

CAD_TEST(parse_faces) {
  std::string error = "untouched";
  std::optional<c::DiffOptions> o = c::parse_diff_args(Args{"--faces", "a.part", "b.part"}, error);
  CAD_CHECK(o.has_value() && o->faces && !o->git && o->old_file == "a.part" && o->new_file == "b.part");
  o = c::parse_diff_args(Args{"a.part", "--faces", "b.part", "--faces"}, error);
  CAD_CHECK(o.has_value() && o->faces && o->old_file == "a.part" && o->new_file == "b.part");
  o = c::parse_diff_args(Args{"a.part", "b.part"}, error);
  CAD_CHECK(o.has_value() && !o->faces);
  o = c::parse_diff_args(Args{"--", "--faces", "b.part"}, error);  // after "--" it is a file
  CAD_CHECK(o.has_value() && !o->faces && o->old_file == "--faces" && o->new_file == "b.part");
  o = c::parse_diff_args(Args{"--git", "p", "o", "1", "m", "n", "2", "m"}, error);
  CAD_CHECK(o.has_value() && o->git && !o->faces);
  CAD_CHECK(error == "untouched");
  CAD_CHECK(!c::parse_diff_args(Args{"--faces", "a.part"}, error).has_value());
  CAD_CHECK(error == "expected two files");
}

CAD_TEST(identity_level) {
  const std::string base = bracket("8", "");
  c::DiffRun r = c::run_diff(faces(), input("old.part", base), input("new.part", base));
  CAD_CHECK(r.status == 0 && r.out.empty() && r.err.empty());

  r = c::run_diff(faces(), input("old.part", base), input("new.part", bracket("10", "")));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out == "> cable_slot.floor moved -2 Z\n");

  const std::string vent =
      "  op pocket \"vent\" {\n    setup top\n    profile rect(center: (50, 50), size: (10, 4))\n"
      "    depth 2\n    corner_radius 1\n  }\n";
  r = c::run_diff(faces(), input("old.part", base), input("new.part", bracket("8", vent)));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out.rfind("+ vent.", 0) == 0);
  CAD_CHECK(r.out.find("\n- ") == std::string::npos && r.out.find("\n> ") == std::string::npos);
  CAD_CHECK(r.out.find("+ vent.floor\n") != std::string::npos);

  r = c::run_diff(faces(), input("old.part", bracket("8", vent)), input("new.part", base));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out.rfind("- vent.", 0) == 0);
  CAD_CHECK(r.out.find("- vent.floor\n") != std::string::npos);
  CAD_CHECK(r.out.find("\n+ ") == std::string::npos && r.out.find("\n> ") == std::string::npos);
  CAD_CHECK(r.out.find("- vent.corner[-X-Y]\n") != std::string::npos);
}

CAD_TEST(failures) {
  const std::string base = bracket("8", "");
  const std::string deep =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  c::DiffRun r = c::run_diff(faces(), input("old.part", "part \"p\" {\n"), input("new.part", base));
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "old.part:2:1: error: expected '}'\n");
  r = c::run_diff(faces(), input("old.part", base), input("new.part", "assembly \"a\" {\n}\n"));
  CAD_CHECK(r.status == 2 && r.out.empty() &&
            r.err == "new.part:1:1: error: not a part: cad diff --faces compares `part` files\n");
  r = c::run_diff(faces(), input("old.part", "assembly \"a\" {\n}\n"), input("new.part", deep));
  CAD_CHECK(r.status == 2 && r.err == "old.part:1:1: error: not a part: cad diff --faces compares `part` files\n");
  r = c::run_diff(faces(), input("old.part", deep), input("new.part", base));
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "old.part:5:3: error: op \"f\": op: too_deep\n");
  r = c::run_diff(faces(), input("old.part", base), input("new.part", deep));
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "new.part:5:3: error: op \"f\": op: too_deep\n");
  r = c::run_diff(faces(), input("old.part", deep), input("new.part", deep));  // both fail: the old side
  CAD_CHECK(r.status == 2 && r.err == "old.part:5:3: error: op \"f\": op: too_deep\n");
}

CAD_TEST(source_level_unchanged) {
  c::DiffOptions plain;
  plain.old_file = "old.part";
  plain.new_file = "new.part";
  const c::DiffRun r = c::run_diff(plain, input("old.part", bracket("8", "")), input("new.part", bracket("10", "")));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out.find("cable_slot") != std::string::npos);
  CAD_CHECK(r.out.find("moved -2 Z") == std::string::npos);
}
