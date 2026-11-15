// diff_geometry_test.cpp — acceptance tests for T-182: `cad diff --geometry`, the geometry level of
// the diff (SPEC §7.1: "volume −945 mm³; mass −2.55 g"), in parse_diff_args and run_diff of
// cad/cli/diff_cmd.hpp.
//
// - parse_diff_args: "--geometry" sets geometry (repeatable; after "--" a file); with --faces or
//   --checks the error "--geometry cannot be combined with --faces or --checks"; --faces with --checks
//   keeps its own message;
// - run_diff with geometry on SPEC §0's bracket: the slot 2 mm deeper (SPEC §7.1's example: volume
//   -944.458 mm^3 with arcs as 64-per-turn chords, mass -2.55 g of 6061-T6); the material changed
//   (volume (0), mass changed); an unknown or missing material (no mass line); the same part (status
//   0, nothing printed); a side that does not parse, is not a part or does not build (status 2).
#include "cad/cli/diff_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

std::string bracket(const std::string& depth, const std::string& material_line) {
  return "part \"bracket\" {\n  units mm\n" + material_line +
         "  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth " + depth + "\n    corner_radius 3\n  }\n"
         "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
}

std::string with(const std::string& depth, const std::string& material) {
  return bracket(depth, "  material \"" + material + "\"\n");
}

c::DiffInput input(std::string name, std::string text) {
  c::DiffInput in;
  in.name = std::move(name);
  in.text = std::move(text);
  return in;
}

c::DiffOptions geometry() {
  c::DiffOptions o;
  o.geometry = true;
  o.old_file = "old.part";
  o.new_file = "new.part";
  return o;
}

const std::string kArrow = " \xE2\x86\x92 ";

}  // namespace

CAD_TEST(parse_geometry) {
  std::string error = "untouched";
  std::optional<c::DiffOptions> o = c::parse_diff_args(Args{"--geometry", "a.part", "b.part"}, error);
  CAD_CHECK(o.has_value() && o->geometry && !o->faces && !o->checks && o->old_file == "a.part");
  o = c::parse_diff_args(Args{"a.part", "--geometry", "b.part", "--geometry"}, error);
  CAD_CHECK(o.has_value() && o->geometry && o->new_file == "b.part");
  o = c::parse_diff_args(Args{"--", "--geometry", "b.part"}, error);
  CAD_CHECK(o.has_value() && !o->geometry && o->old_file == "--geometry");
  o = c::parse_diff_args(Args{"a.part", "b.part"}, error);
  CAD_CHECK(o.has_value() && !o->geometry);
  CAD_CHECK(error == "untouched");
  CAD_CHECK(!c::parse_diff_args(Args{"--geometry", "--faces", "a", "b"}, error).has_value());
  CAD_CHECK(error == "--geometry cannot be combined with --faces or --checks");
  CAD_CHECK(!c::parse_diff_args(Args{"--checks", "a", "--geometry", "b"}, error).has_value());
  CAD_CHECK(error == "--geometry cannot be combined with --faces or --checks");
  CAD_CHECK(!c::parse_diff_args(Args{"--faces", "--checks", "--geometry", "a", "b"}, error).has_value());
  CAD_CHECK(error == "--faces and --checks cannot be combined");
}

CAD_TEST(geometry_level) {
  const std::string base = with("8", "6061-T6");
  c::DiffRun r = c::run_diff(geometry(), input("old.part", base), input("new.part", base));
  CAD_CHECK(r.status == 0 && r.out.empty() && r.err.empty());

  r = c::run_diff(geometry(), input("old.part", base), input("new.part", with("10", "6061-T6")));
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out == "volume 109668.881" + kArrow + "108724.423 mm^3 (-944.458)\n"
                     "mass 296.106" + kArrow + "293.556 g (-2.55)\n");

  r = c::run_diff(geometry(), input("old.part", with("10", "6061-T6")), input("new.part", base));
  CAD_CHECK(r.status == 1 && r.out == "volume 108724.423" + kArrow + "109668.881 mm^3 (+944.458)\n"
                                       "mass 293.556" + kArrow + "296.106 g (+2.55)\n");

  r = c::run_diff(geometry(), input("old.part", base), input("new.part", with("8", "7075-T6")));
  CAD_CHECK(r.status == 1 && r.out == "volume 109668.881" + kArrow + "109668.881 mm^3 (0)\n"
                                       "mass 296.106" + kArrow + "308.17 g (+12.064)\n");

  r = c::run_diff(geometry(), input("old.part", base), input("new.part", with("10", "unobtainium")));
  CAD_CHECK(r.status == 1 && r.out == "volume 109668.881" + kArrow + "108724.423 mm^3 (-944.458)\n");

  r = c::run_diff(geometry(), input("old.part", with("8", "unobtainium")), input("new.part", with("10", "6061-T6")));
  CAD_CHECK(r.status == 1 && r.out == "volume 109668.881" + kArrow + "108724.423 mm^3 (-944.458)\n");  // both needed

  r = c::run_diff(geometry(), input("old.part", bracket("8", "")), input("new.part", bracket("10", "")));
  CAD_CHECK(r.status == 1 && r.out == "volume 109668.881" + kArrow + "108724.423 mm^3 (-944.458)\n");

  // An unknown material with the same volume: nothing to report.
  r = c::run_diff(geometry(), input("old.part", base), input("new.part", with("8", "unobtainium")));
  CAD_CHECK(r.status == 0 && r.out.empty());
  r = c::run_diff(geometry(), input("old.part", with("8", "6061-t6")), input("new.part", base));
  CAD_CHECK(r.status == 0 && r.out.empty());  // the same material in other case
}

CAD_TEST(failures) {
  const std::string base = with("8", "6061-T6");
  const std::string deep =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  c::DiffRun r = c::run_diff(geometry(), input("old.part", "part \"p\" {\n"), input("new.part", base));
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "old.part:2:1: error: expected '}'\n");
  r = c::run_diff(geometry(), input("old.part", base), input("new.part", "assembly \"a\" {\n}\n"));
  CAD_CHECK(r.status == 2 && r.err == "new.part:1:1: error: not a part: cad diff --geometry compares `part` files\n");
  r = c::run_diff(geometry(), input("old.part", base), input("new.part", deep));
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "new.part:5:3: error: op \"f\": op: too_deep\n");
}
