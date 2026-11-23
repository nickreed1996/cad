// explain_cmd_test.cpp — acceptance tests for T-183: surface_text and run_explain in
// cad/cli/explain_cmd.hpp, the decisions of `cad explain` (SPEC §10: what created an entity and what
// references it).
//
// - run_explain on SPEC §0's bracket: a plane face, a corner (cylinder, radius 3, three checks), a
//   bore (a shared tap ratio result listing four bores), a stock face (no checks), all exact; a name
//   that is not a face (status 1); a part whose rules do not apply (checks not run);
// - surface_text: plane, cylinder with radius, any other kind "other";
// - failures: does not parse, not a part, does not build (status 1, one line).
#include "cad/cli/explain_cmd.hpp"
#include "cad_test.hpp"

#include <string>

namespace c = cad::cli;
namespace topo = cad::topo;

namespace {

std::string spec(const std::string& process_extra) {
  return "part \"bracket\" {\n"
         "  units mm\n"
         "  material \"6061-T6\"\n"
         "  process mill_3axis { stock block(100, 60, 20)" + process_extra + " }\n"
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
         "    corner_radius 3\n"
         "  }\n"
         "  op hole \"mount[1..4]\" {\n"
         "    setup top\n"
         "    type tapped \"M5x0.8\"\n"
         "    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
         "  }\n"
         "}\n";
}

}  // namespace

CAD_TEST(bracket) {
  const std::string s = spec("");
  c::ExplainRun r = c::run_explain(s, "bracket.part", "cable_slot.floor");
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out ==
            "cable_slot.floor\n"
            "  created by: op pocket \"cable_slot\" (line 12)\n"
            "  surface: plane\n"
            "  checks: 2\n"
            "    ok   cable_slot.floor: reach 1 >= 0 (access)\n"
            "    ok   cable_slot.floor: floor_thickness 11 >= 1 (min_floor)\n");
  r = c::run_explain(s, "bracket.part", "cable_slot.corner[+X+Y]");
  CAD_CHECK(r.status == 0 &&
            r.out ==
                "cable_slot.corner[+X+Y]\n"
                "  created by: op pocket \"cable_slot\" (line 12)\n"
                "  surface: cylinder, radius 3\n"
                "  checks: 4\n"
                "    ok   cable_slot.corner[+X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)\n"
                "    ok   cable_slot.corner[+X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)\n"
                "    ok   cable_slot.corner[+X+Y]: reach 1 >= 1 (access)\n"
                "    ok   cable_slot.corner[+X+Y]: wall_thickness 23.507 >= 1 (min_wall)\n");
  r = c::run_explain(s, "bracket.part", "mount[1].bore");
  CAD_CHECK(r.status == 0 &&
            r.out ==
                "mount[1].bore\n"
                "  created by: op hole \"mount[1..4]\" (line 18)\n"
                "  surface: cylinder, radius 2.1\n"
                "  checks: 3\n"
                "    ok   mount[1].bore: reach 1 >= 1 (access)\n"
                "    ok   mount[1].bore: wall_thickness 7.913 >= 1 (min_wall)\n"
                "    ok   mount[1].bore & mount[2].bore & mount[3].bore & mount[4].bore: tap_depth_ratio 2 <= 3 (M5x0.8)\n");
  r = c::run_explain(s, "bracket.part", "stock.bottom");
  CAD_CHECK(r.status == 0 &&
            r.out == "stock.bottom\n  created by: process mill_3axis (line 4)\n  surface: plane\n  checks: 0\n");
  r = c::run_explain(s, "bracket.part", "mount[4].bore");
  CAD_CHECK(r.status == 0 && r.out.find("    ok   mount[4].bore: wall_thickness") != std::string::npos &&
            r.out.find("& mount[4].bore: tap_depth_ratio") != std::string::npos);
  r = c::run_explain(s, "bracket.part", "nope");
  CAD_CHECK(r.status == 1 && r.out.empty() && r.err == "bracket.part: error: no face named 'nope'\n");
  r = c::run_explain(s, "bracket.part", "stock.top");  // milled away by top_face
  CAD_CHECK(r.status == 1 && r.err == "bracket.part: error: no face named 'stock.top'\n");
  r = c::run_explain(spec("; rule min_walls = 2"), "p.part", "cable_slot.floor");
  CAD_CHECK(r.status == 0 && r.out ==
                                 "cable_slot.floor\n"
                                 "  created by: op pocket \"cable_slot\" (line 12)\n"
                                 "  surface: plane\n"
                                 "  checks: not run (cad check p.part says why)\n");
}

CAD_TEST(surfaces) {
  topo::Body b;
  cad::geom::Plane p;
  cad::geom::Cylinder cy;
  cy.radius = 6.35;
  topo::Face f;
  f.surface = topo::add_surface(b, p);
  b.faces.push_back(f);
  f.surface = topo::add_surface(b, cy);
  b.faces.push_back(f);
  f.surface = topo::SurfaceRef{topo::SurfaceKind::cone, 0};
  b.faces.push_back(f);
  f.surface = topo::SurfaceRef{topo::SurfaceKind::none, 0};
  b.faces.push_back(f);
  CAD_CHECK(c::surface_text(b, 0) == "plane");
  CAD_CHECK(c::surface_text(b, 1) == "cylinder, radius 6.35");
  CAD_CHECK(c::surface_text(b, 2) == "other");
  CAD_CHECK(c::surface_text(b, 3) == "other");
}

CAD_TEST(helpers) {
  topo::Body b;
  b.faces.resize(4);
  b.faces[1].alive = false;
  const std::vector<std::string> names = {"a", "x", "x", "b"};
  CAD_CHECK(c::find_face(b, names, "x") == 2);  // the dead face 1 is skipped
  CAD_CHECK(c::find_face(b, names, "a") == 0);
  CAD_CHECK(c::find_face(b, names, "zz") == 4);
  CAD_CHECK(c::origin_text(c::NameRow{"n", "op pocket \"s\"", 7}) == "op pocket \"s\" (line 7)");
  CAD_CHECK(c::origin_text(c::NameRow{"n", "(unknown)", 0}) == "(unknown)");
  cad::check::CheckResult r1;
  r1.rule = "wall_thickness";
  r1.entities = {"a", "a"};  // listed twice: one line
  r1.measured = 2;
  r1.required = 1;
  r1.note = "min_wall";
  cad::check::CheckResult r2 = r1;
  r2.entities = {"b", "a"};
  cad::check::CheckResult r3 = r1;
  r3.entities = {"b"};
  const std::vector<cad::check::CheckResult> results = {r1, r2, r3};
  const std::vector<std::string> lines = c::check_lines(results, "a");
  CAD_REQUIRE(lines.size() == 2);
  CAD_CHECK(lines[0] == "ok   a & a: wall_thickness 2 >= 1 (min_wall)");
  CAD_CHECK(lines[1] == "ok   b & a: wall_thickness 2 >= 1 (min_wall)");
  CAD_CHECK(c::check_lines(results, "zz").empty());
}

CAD_TEST(failures) {
  c::ExplainRun r = c::run_explain("part \"p\" {\n  units mm\n  process {\n}\n", "x.part", "a");
  CAD_CHECK(r.status == 1 && r.out.empty() && r.err == "x.part:5:1: error: expected '}'\n");
  r = c::run_explain("assembly \"a\" {\n}\n", "a.asm", "a");
  CAD_CHECK(r.status == 1 && r.err == "a.asm:1:1: error: not a part: cad explain explains the faces of `part` files\n");
  r = c::run_explain("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                     "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n",
                     "p.part", "f.floor");
  CAD_CHECK(r.status == 1 && r.out.empty() && r.err == "p.part:5:3: error: op \"f\": op: too_deep\n");
}
