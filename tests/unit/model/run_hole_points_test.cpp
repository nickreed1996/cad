// run_hole_points_test.cpp — acceptance tests for T-230: the hole op takes `pattern points(...)`
// (SPEC §4.4's explicit list of points) as well as grid and circular (cad/model/run_hole.hpp,
// read_points of T-228), through build_part.
//
// - three holes at the points written, in that order, named pin[1] .. pin[3]; one point with no
//   range; a range that does not start at 1; with `skip`;
// - grid and circular still work, and their own errors are still theirs;
// - errors, each with the statement (and expression or instance) it names and no hole kept: the
//   points pattern's own errors, a pattern no reader takes, a count that is not the name's range,
//   a hole that fails (off the part; two points in one place).
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/pattern_points.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

// A plate 100 x 60 x 20 with 1 milled off the top (6 faces), then `ops`.
std::string part(std::string_view ops) {
  return "part \"flange\" {\n"                                    // line 1
         "  units mm\n"                                           // 2
         "  process mill_3axis { stock block(100, 60, 20) }\n"    // 3
         "  setup top { access +Z }\n"                            // 4
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n" +  // 5 .. 8
         std::string(ops) + "}\n";
}

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(std::string_view ops) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(part(ops)), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

// The op `hole "<name>"`, drilled 6 in diameter and 10 deep, with the pattern on line 13.
std::string hole(std::string_view name, std::string_view pattern) {
  return "  op hole \"" + std::string(name) + "\" {\n"   // 9
         "    setup top\n"                               // 10
         "    type drilled\n    diameter 6\n"            // 11, 12
         "    pattern " + std::string(pattern) + "\n"    // 13: the call at column 13
         "    depth 10\n"                                // 14
         "  }\n";
}

// Face `name` is a cylinder of radius 3 whose axis passes through (x, y).
bool bore_at(const m::PartState& s, std::string_view name, double x, double y) {
  for (std::size_t f = 0; f < s.names.size(); ++f) {
    if (s.names[f] != name) continue;
    const cad::topo::Face& face = s.body.faces[f];
    if (face.surface.kind != cad::topo::SurfaceKind::cylinder) return false;
    const cad::geom::Cylinder& c = s.body.cylinders[face.surface.index];
    return std::fabs(c.frame.origin.x - x) < 1e-9 && std::fabs(c.frame.origin.y - y) < 1e-9 &&
           std::fabs(c.radius - 3.0) < 1e-12;
  }
  return false;
}

// The build failed in the hole op (op index 1) with run error `e`, at a `pattern` statement on line
// 13 when at_pattern, else at the op statement on line 9; no hole was kept.
bool failed(const Built& b, m::RunError e, bool at_pattern) {
  if (!b.parsed || b.r.error != m::BuildError::op || b.r.op != 1u || b.r.run.error != e) return false;
  // The build names the op statement; the runner's result names the statement to blame.
  if (b.r.stmt >= b.tree.statements.size() || b.r.run.stmt >= b.tree.statements.size()) return false;
  if (b.tree.statements[b.r.stmt].keyword != "op" || b.tree.statements[b.r.stmt].line != 9u) return false;
  const l::Statement& st = b.tree.statements[b.r.run.stmt];
  if (at_pattern ? !(st.keyword == "pattern" && st.line == 13u) : !(st.keyword == "op" && st.line == 9u)) return false;
  for (const std::string& n : b.r.state.names)
    if (n.find("bore") != std::string::npos) return false;
  return true;
}

// The expression the failure names is on line 13 at `column`.
bool expr_at(const Built& b, std::uint32_t column) {
  const l::ExprId e = b.r.run.expr;
  return e != 0u && e < b.tree.exprs.size() && b.tree.exprs[e].line == 13u && b.tree.exprs[e].column == column;
}

}  // namespace

CAD_TEST(three_points) {
  const Built b = build(hole("pin[1..3]", "points((12, 10), (40, 22), (71, 48))"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
  const m::PartState& s = b.r.state;
  CAD_REQUIRE(s.names.size() == 12u);
  CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
            Names({"pin[1].bore", "pin[1].floor", "pin[2].bore", "pin[2].floor", "pin[3].bore", "pin[3].floor"}));
  CAD_CHECK(bore_at(s, "pin[1].bore", 12.0, 10.0) && bore_at(s, "pin[2].bore", 40.0, 22.0) &&
            bore_at(s, "pin[3].bore", 71.0, 48.0));
  CAD_CHECK(cad::topo::check_topology(s.body).empty());
  // The order written is the index order: the same points the other way round.
  const Built c = build(hole("pin[1..3]", "points((71, 48), (40, 22), (12, 10))"));
  CAD_REQUIRE(c.parsed && c.r.error == m::BuildError::none);
  CAD_CHECK(bore_at(c.r.state, "pin[1].bore", 71.0, 48.0) && bore_at(c.r.state, "pin[3].bore", 12.0, 10.0));
}

CAD_TEST(one_point_ranges_and_skip) {
  // One point and a name with no range: the op's own name.
  {
    const Built b = build(hole("vent", "points((50, 30))"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
    CAD_CHECK(Names(b.r.state.names.begin() + 6, b.r.state.names.end()) == Names({"vent.bore", "vent.floor"}));
    CAD_CHECK(bore_at(b.r.state, "vent.bore", 50.0, 30.0));
  }
  // A range from 4: the first point written is pin[4].
  {
    const Built b = build(hole("pin[4..5]", "points((20, 20), (80, 40))"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 10u);
    CAD_CHECK(bore_at(b.r.state, "pin[4].bore", 20.0, 20.0) && bore_at(b.r.state, "pin[5].bore", 80.0, 40.0));
  }
  // With skip: the second point is not cut and the third is still pin[3].
  {
    const Built b = build("  op hole \"pin[1..3]\" {\n    setup top\n    type drilled\n    diameter 6\n"
                          "    pattern points((12, 10), (40, 22), (71, 48))\n    depth 10\n    skip [2]\n  }\n");
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 10u);
    CAD_CHECK(bore_at(b.r.state, "pin[1].bore", 12.0, 10.0) && bore_at(b.r.state, "pin[3].bore", 71.0, 48.0));
    CAD_CHECK(b.r.state.names[8] == "pin[3].bore");
  }
}

CAD_TEST(the_other_patterns_as_before) {
  {
    const Built b = build(hole("m[1..4]", "grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 14u);
    CAD_CHECK(bore_at(b.r.state, "m[1].bore", 10.0, 10.0) && bore_at(b.r.state, "m[4].bore", 90.0, 50.0));
  }
  {
    const Built b = build(hole("bolt[1..4]", "circular(center: (50, 30), radius: 20, count: 4)"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 14u);
    CAD_CHECK(bore_at(b.r.state, "bolt[1].bore", 70.0, 30.0) && bore_at(b.r.state, "bolt[2].bore", 50.0, 50.0));
  }
  // Their own errors are theirs, not "unknown" from a later reader.
  {
    const Built b = build(hole("m[1..4]", "grid(origin: (10, 10), pitch: (0, 40), count: (2, 2))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::not_positive && expr_at(b, 44));
  }
  {
    const Built b = build(hole("bolt[1..4]", "circular(center: (50, 30), count: 4)"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::bad_args && expr_at(b, 13));
  }
}

CAD_TEST(pattern_errors) {
  // The points pattern's own errors, at the pattern statement and the node read_points names.
  {
    const Built b = build(hole("pin[1..3]", "points()"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::bad_args && expr_at(b, 13));
  }
  {
    const Built b = build(hole("pin[1..3]", "points((12, 10), at: (40, 22), (71, 48))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::bad_args && expr_at(b, 13));
  }
  {
    const Built b = build(hole("pin[1..3]", "points((12, 10), 40, (71, 48))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::not_pair && expr_at(b, 30));
  }
  {
    const Built b = build(hole("pin[1..3]", "points((12, 10), (40, nope), (71, 48))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::eval && expr_at(b, 35));
  }
  {
    const Built b = build(hole("pin[1..3]", "points((12, 10), (40, 22), (30deg, 48))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::not_length && expr_at(b, 41));
  }
  // A pattern no reader takes is still unknown, at the call.
  for (const char* p : {"along_curve(count: 3)", "Points((12, 10), (40, 22), (71, 48))", "point((12, 10))",
                        "polygon((12, 10), (40, 22), (71, 48))"}) {
    const Built b = build(hole("pin[1..3]", p));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::unknown_pattern && expr_at(b, 13));
  }
}

CAD_TEST(count_and_hole_errors) {
  // The number of points is not the size of the name's range: at the pattern statement.
  {
    const Built b = build(hole("pin[1..4]", "points((12, 10), (40, 22), (71, 48))"));
    CAD_CHECK(failed(b, m::RunError::count, true) && b.r.run.expr == 0u);
  }
  {
    const Built b = build(hole("pin[1..2]", "points((12, 10), (40, 22), (71, 48))"));
    CAD_CHECK(failed(b, m::RunError::count, true));
  }
  {
    const Built b = build(hole("pin", "points((12, 10), (40, 22))"));
    CAD_CHECK(failed(b, m::RunError::count, true));
  }
  // The second point is off the part: the op fails there and keeps no hole.
  {
    const Built b = build(hole("pin[1..3]", "points((12, 10), (140, 22), (71, 48))"));
    CAD_CHECK(failed(b, m::RunError::recess, false) && b.r.run.instance == 2u && b.r.run.op_error != 0u);
  }
  // Two points in one place: the second hole has no face to be cut into.
  {
    const Built b = build(hole("pin[1..3]", "points((12, 10), (40, 22), (12, 10))"));
    CAD_CHECK(failed(b, m::RunError::recess, false) && b.r.run.instance == 3u);
  }
  // An earlier statement's error still comes first.
  {
    const Built b = build("  op hole \"pin[1..3]\" {\n    setup top\n    type drilled\n    diameter 6\n"
                          "    pattern points((12, 10), 40)\n    depth 0\n  }\n");
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
    CAD_CHECK(b.r.run.error == m::RunError::argument);
  }
}
