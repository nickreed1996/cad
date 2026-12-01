// run_hole_through_test.cpp — acceptance tests for T-434: `depth through` in `op hole`
// (cad/model/run_hole.hpp; D-065 points 1, 5).
//
// - a 4 mm lid: drilled holes through in a pattern with a skip, a tapped hole through: the part builds,
//   each instance names its bore and nothing else, the volume is the exact one within the mesher's
//   chords, the part is valid;
// - reamed through; a blind hole beside them is unchanged;
// - counterbored and countersunk refuse it (hole_type: through_not_supported at the `through`);
//   a misspelt `through` is a depth that does not evaluate; a column that is in the way is
//   recess: through_placement.
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/error_names.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace md = cad::model;

namespace {

struct Built {
  l::SyntaxTree tree;
  md::BuildResult r;
  bool parsed = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d);
  if (b.parsed) b.r = md::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

std::string lid(const std::string& ops) {
  return "part \"lid\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 4) }\n"
         "  setup top { access +Z }\n  setup under { access -Z }\n" + ops + "}\n";  // ops from line 6
}

std::string hole(const std::string& name, const std::string& type, const std::string& depth, const std::string& pattern,
                 const std::string& extra = "") {
  return "  op hole \"" + name + "\" {\n    setup top\n    type " + type + "\n" + extra + "    depth " + depth +
         "\n    pattern " + pattern + "\n  }\n";
}

double volume(const md::PartState& s) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(s.body);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

constexpr double kPi = std::numbers::pi;

}  // namespace

CAD_TEST(through_a_lid) {
  const Built b = build(lid("  op hole \"h[1..4]\" {\n    setup top\n    type drilled\n    diameter 5.5\n    depth through\n"
                            "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n    skip [3]\n  }\n" +
                            hole("t", "tapped \"M5x0.8\"", "through", "grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))")));
  CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::none);
  const std::vector<std::string>& got = b.r.state.names;
  // The six stock faces first (make_stock's order), then the bores in instance order.
  CAD_CHECK(got.size() == 10u && b.r.state.body.faces.size() == 10u);
  CAD_CHECK(std::vector<std::string>(got.begin() + 6, got.end()) ==
            std::vector<std::string>({"h[1].bore", "h[2].bore", "h[4].bore", "t.bore"}));
  for (const std::string& n : got) CAD_CHECK(n.find("floor") == std::string::npos);
  CAD_CHECK(cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty());
  // 5.5 drill and M5's 4.2 tap drill, 4 deep: 3 * pi * 2.75^2 * 4 + pi * 2.1^2 * 4.
  CAD_CHECK(std::fabs(volume(b.r.state) - (24000.0 - 3.0 * kPi * 2.75 * 2.75 * 4.0 - kPi * 2.1 * 2.1 * 4.0)) < 1.5);
}

CAD_TEST(reamed_and_blind) {
  const Built b = build(lid(hole("r", "reamed\n    diameter 6", "through", "grid(origin: (20, 30), pitch: (1, 1), count: (1, 1))") +
                            hole("b", "drilled\n    diameter 5", "2", "grid(origin: (80, 30), pitch: (1, 1), count: (1, 1))")));
  CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::none);
  const std::vector<std::string>& n = b.r.state.names;
  CAD_CHECK(n.size() == 9u && n[6] == "r.bore" && n[7] == "b.bore" && n[8] == "b.floor");
}

CAD_TEST(refusals) {
  {
    const Built b = build(lid(hole("cb", "counterbored\n    diameter 5.5\n    counterbore_diameter 10\n    counterbore_depth 2",
                                   "through", "grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))")));
    CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::op);
    CAD_CHECK(md::build_error_line(b.tree, b.r, "p.part") == "p.part:12:11: error: op \"cb\": hole_type: through_not_supported\n");
  }
  {
    const Built b = build(lid(hole("cs", "countersunk\n    diameter 5.5\n    countersink_diameter 10", "through",
                                   "grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))")));
    CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::op);
    CAD_CHECK(md::build_message(b.tree, b.r) == "op \"cs\": hole_type: through_not_supported");
  }
  {
    const Built b = build(lid(hole("e", "drilled\n    diameter 5.5", "thru", "grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))")));
    CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::op);
    CAD_CHECK(md::build_message(b.tree, b.r) == "op \"e\": argument: eval");
  }
  {
    // A blind hole from below at the same place first: the through hole's column is not clear.
    const Built b = build(lid("  op hole \"u\" {\n    setup under\n    type drilled\n    diameter 4\n    depth 2\n"
                              "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" +
                              hole("t", "drilled\n    diameter 5.5", "through", "grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))")));
    CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::op);
    CAD_CHECK(md::build_message(b.tree, b.r) == "op \"t\": recess: through_placement");
  }
  CAD_CHECK(md::error_name(md::HoleError::through_not_supported) == "through_not_supported");
}
