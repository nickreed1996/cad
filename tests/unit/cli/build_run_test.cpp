// build_run_test.cpp — acceptance tests for T-146: run_build in cad/cli/build_run.hpp, the whole of
// `cad build` on a source text without any file.
//
// - SPEC §0's bracket, verbatim: status 0, the summary line (23 faces; the volume of the mesh, whose
//   arcs are chords at 64 per turn: 109668.881 mm^3), the names with --names, the STL bytes with -o
//   (header "cad build", one record per mesh triangle), the same bytes on a second run;
// - a file that does not parse, a file that is not a part, a part that does not build: status 1, one
//   error line on err, nothing on out and no STL.
#include "cad/cli/build_run.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_cmd.hpp"

namespace c = cad::cli;

namespace {

const char* kSpec =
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

const char* kSummary = "bracket: 23 faces, volume 109668.881 mm^3\n";

const char* kNames =
    "stock.bottom\nstock.side[-Y]\nstock.side[+X]\nstock.side[+Y]\nstock.side[-X]\ntop_face.floor\n"
    "cable_slot.floor\ncable_slot.wall[-Y]\ncable_slot.corner[+X-Y]\ncable_slot.wall[+X]\n"
    "cable_slot.corner[+X+Y]\ncable_slot.wall[+Y]\ncable_slot.corner[-X+Y]\ncable_slot.wall[-X]\n"
    "cable_slot.corner[-X-Y]\nmount[1].bore\nmount[1].floor\nmount[2].bore\nmount[2].floor\nmount[3].bore\n"
    "mount[3].floor\nmount[4].bore\nmount[4].floor\n";

std::uint32_t u32_le(const std::vector<std::uint8_t>& b, std::size_t at) {
  return static_cast<std::uint32_t>(b[at]) | (static_cast<std::uint32_t>(b[at + 1]) << 8) |
         (static_cast<std::uint32_t>(b[at + 2]) << 16) | (static_cast<std::uint32_t>(b[at + 3]) << 24);
}

}  // namespace

CAD_TEST(bracket) {
  const c::BuildRun plain = c::run_build(kSpec, "bracket.part", c::BuildOptions{});
  CAD_CHECK(plain.status == 0 && plain.out == kSummary && plain.err.empty() && plain.stl.empty());

  c::BuildOptions names;
  names.names = true;
  const c::BuildRun n = c::run_build(kSpec, "bracket.part", names);
  CAD_CHECK(n.status == 0 && n.out == std::string(kSummary) + kNames && n.err.empty() && n.stl.empty());

  c::BuildOptions stl;
  stl.stl = "out.stl";
  const c::BuildRun s = c::run_build(kSpec, "bracket.part", stl);
  CAD_REQUIRE(s.status == 0 && s.out == kSummary && s.err.empty());
  CAD_REQUIRE(s.stl.size() >= 84u);
  CAD_CHECK(std::string(s.stl.begin(), s.stl.begin() + 9) == "cad build");
  for (std::size_t i = 9; i < 80; ++i) CAD_CHECK(s.stl[i] == 0u);
  const std::uint32_t tris = u32_le(s.stl, 80);
  CAD_CHECK(s.stl.size() == 84u + 50u * static_cast<std::size_t>(tris));
  // The same source gives the same bytes, whatever the file is called (D-004).
  const c::BuildRun again = c::run_build(kSpec, "other name.part", stl);
  CAD_CHECK(again.stl == s.stl);
  CAD_CHECK(tris > 100u);
}

CAD_TEST(failures) {
  {  // does not parse: the parser's diagnostic
    const c::BuildRun r = c::run_build("part \"p\" {\n  units mm\n  process {\n}\n", "x.part", c::BuildOptions{});
    CAD_CHECK(r.status == 1 && r.out.empty() && r.stl.empty() && r.err == "x.part:5:1: error: expected '}'\n");
  }
  {  // parses, but is not a part
    c::BuildOptions o;
    o.stl = "a.stl";
    o.names = true;
    const c::BuildRun r = c::run_build("assembly \"a\" {\n}\n", "a.asm", o);
    CAD_CHECK(r.status == 1 && r.out.empty() && r.stl.empty() &&
              r.err == "a.asm:1:1: error: not a part: cad build builds `part` files\n");
  }
  {  // a part that does not build: build_error_line
    c::BuildOptions o;
    o.stl = "a.stl";
    const c::BuildRun r = c::run_build("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                                       "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n"
                                       "    depth 30\n  }\n}\n",
                                       "p.part", o);
    CAD_CHECK(r.status == 1 && r.out.empty() && r.stl.empty() &&
              r.err == "p.part:5:3: error: op \"f\": op: too_deep\n");
  }
  {  // an empty part
    const c::BuildRun r = c::run_build("part \"p\" {\n}\n", "p.part", c::BuildOptions{});
    CAD_CHECK(r.status == 1 && r.err == "p.part:1:1: error: units: missing\n");
  }
  CAD_CHECK(c::kBuildTolerance > 0.0 && c::kBuildTolerance < 1e-5);
}
