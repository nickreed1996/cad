// run_hole_circular_test.cpp — acceptance tests for T-218: the hole op takes `pattern circular(...)`
// as well as `pattern grid(...)` (cad/model/run_hole.hpp, read_circular of T-216), through build_part.
//
// - a bolt circle: four drilled holes at (70, 30), (50, 50), (30, 30), (50, 10) in that order, named
//   bolt[1].bore, bolt[1].floor, ... after the earlier names; a start angle; one hole with no range;
// - a grid still works, and a grid's own errors are still the grid's;
// - errors, each with the statement (and expression or instance) it names and no hole kept: a
//   circular pattern's own error, a pattern neither reader takes, a count that is not the name's
//   range, a hole that fails on the second instance.
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/pattern_circular.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

constexpr double kPi = std::numbers::pi;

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

CAD_TEST(bolt_circle) {
  const Built b = build(hole("bolt[1..4]", "circular(center: (50, 30), radius: 20, count: 4)"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
  const m::PartState& s = b.r.state;
  CAD_REQUIRE(s.names.size() == 14u);
  CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
            Names({"bolt[1].bore", "bolt[1].floor", "bolt[2].bore", "bolt[2].floor", "bolt[3].bore", "bolt[3].floor",
                   "bolt[4].bore", "bolt[4].floor"}));
  // Counter-clockwise from +X, seen from +Z.
  CAD_CHECK(bore_at(s, "bolt[1].bore", 70.0, 30.0) && bore_at(s, "bolt[2].bore", 50.0, 50.0));
  CAD_CHECK(bore_at(s, "bolt[3].bore", 30.0, 30.0) && bore_at(s, "bolt[4].bore", 50.0, 10.0));
  CAD_CHECK(cad::topo::check_topology(s.body).empty());
}

CAD_TEST(start_and_ranges) {
  // Three holes from 45 degrees, the range starting at 5.
  {
    const Built b = build(hole("pin[5..7]", "circular(center: (50, 30), radius: 15, count: 3, start: 45deg)"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 12u);
    const char* names[] = {"pin[5].bore", "pin[6].bore", "pin[7].bore"};
    for (int k = 0; k < 3; ++k) {
      const double a = kPi / 4.0 + static_cast<double>(k) * (2.0 * kPi / 3.0);
      CAD_CHECK(bore_at(b.r.state, names[k], 50.0 + 15.0 * std::cos(a), 30.0 + 15.0 * std::sin(a)));
    }
    CAD_CHECK(b.r.state.names[7] == "pin[5].floor" && b.r.state.names[11] == "pin[7].floor");
  }
  // One instance and a name with no range: the op's own name, at the start angle.
  {
    const Built b = build(hole("vent", "circular(center: (50, 30), radius: 10, count: 1, start: 90deg)"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 8u);
    CAD_CHECK(b.r.state.names[6] == "vent.bore" && b.r.state.names[7] == "vent.floor");
    CAD_CHECK(bore_at(b.r.state, "vent.bore", 50.0, 40.0));
  }
  // A grid is still a grid.
  {
    const Built b = build(hole("m[1..2]", "grid(origin: (20, 20), pitch: (60, 1), count: (2, 1))"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 10u);
    CAD_CHECK(bore_at(b.r.state, "m[1].bore", 20.0, 20.0) && bore_at(b.r.state, "m[2].bore", 80.0, 20.0));
  }
  // Two ops, one of each pattern.
  {
    const Built b = build(hole("a[1..2]", "grid(origin: (10, 10), pitch: (80, 1), count: (2, 1))") +
                          hole("b[1..2]", "circular(center: (50, 30), radius: 10, count: 2)"));
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 14u);
    CAD_CHECK(bore_at(b.r.state, "a[2].bore", 90.0, 10.0) && bore_at(b.r.state, "b[1].bore", 60.0, 30.0) &&
              bore_at(b.r.state, "b[2].bore", 40.0, 30.0));
  }
}

CAD_TEST(pattern_errors) {
  // The circular reader's own errors, with its statement and expression.
  {
    const Built b = build(hole("bolt[1..4]", "circular(center: (50, 30), radius: 0, count: 4)"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::not_positive && expr_at(b, 48));
  }
  {
    const Built b = build(hole("bolt[1..4]", "circular(center: (50, 30), radius: 20, count: 4, start: 5mm)"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::not_angle && expr_at(b, 69));
  }
  {
    const Built b = build(hole("bolt[1..4]", "circular(center: (50, 30), count: 4)"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::bad_args && expr_at(b, 13));
  }
  // A pattern neither reader takes.
  for (const char* p : {"along_curve(count: 4)", "spiral(turns: 2, count: 4)", "Circular(center: (50, 30), radius: 20, count: 4)"}) {
    const Built b = build(hole("bolt[1..4]", p));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::unknown_pattern && expr_at(b, 13));
  }
  // A grid's own errors are still the grid's, not "unknown" from the circular reader.
  {
    const Built b = build(hole("bolt[1..4]", "grid(origin: (10, 10), pitch: (0, 40), count: (2, 2))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::not_positive && expr_at(b, 44));
  }
  {
    const Built b = build(hole("bolt[1..4]", "grid(origin: (10, 10), count: (2, 2))"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::bad_args && expr_at(b, 13));
  }
  // Not a call at all: bad_form, no expression.
  {
    const Built b = build(hole("bolt[1..4]", "circular"));
    CAD_CHECK(failed(b, m::RunError::pattern, true) && b.r.run.pattern == m::PatternError::bad_form && b.r.run.expr == 0u);
  }
}

CAD_TEST(count_and_recess_errors) {
  // The count against the name's range, reported at the pattern statement.
  {
    const Built b = build(hole("bolt[1..3]", "circular(center: (50, 30), radius: 20, count: 4)"));
    CAD_CHECK(failed(b, m::RunError::count, true));
  }
  {
    const Built b = build(hole("bolt", "circular(center: (50, 30), radius: 20, count: 2)"));
    CAD_CHECK(failed(b, m::RunError::count, true));
  }
  {
    const Built b = build(hole("bolt[1..5]", "circular(center: (50, 30), radius: 20, count: 4)"));
    CAD_CHECK(failed(b, m::RunError::count, true));
  }
  // Radius 40 about (50, 30): instance 1 at (90, 30) is on the part, instance 2 at (50, 70) is off
  // it. The op fails at instance 2 (index 3 + 1) and instance 1 is not kept.
  {
    const Built b = build(hole("bolt[3..6]", "circular(center: (50, 30), radius: 40, count: 4)"));
    CAD_CHECK(failed(b, m::RunError::recess, false) && b.r.run.instance == 4u);
    CAD_CHECK(b.r.state.names.size() == 6u);
  }
}
