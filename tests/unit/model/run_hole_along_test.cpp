// run_hole_along_test.cpp — acceptance tests for T-407: the hole op takes `pattern along_curve(...)`
// (cad/model/run_hole.hpp with read_along_curve of T-406; D-057), through build_part.
//
// - four holes along a sketched line, named pin[1] .. pin[4] in order from the path's start; a range
//   that does not start at 1; around a sketched slot (lines and arcs, closed); with `skip`;
// - points, grid and circular still work;
// - errors: along_curve's own (named in the message), a pattern no reader takes, a count that is not the
//   name's range; no hole kept.
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

constexpr double kPi = 3.14159265358979323846;

// A plate 100 x 60 x 20 with 1 milled off the top (6 faces), a sketched line `row` from (20, 30) to
// (80, 30) and the slot `s` of center (50, 30), size 60 x 20, then `ops`.
std::string part(std::string_view ops) {
  return "part \"flange\" {\n"
         "  units mm\n"
         "  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n"
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op sketch \"row\" {\n    point a(20, 30)\n    point b(80, 30)\n    line a b\n    fix a\n    fix b\n  }\n"
         "  op sketch \"s\" {\n    point a(30, 20)\n    point b(68, 21)\n    point c(70, 39)\n    point d(28, 41)\n"
         "    point m(72, 29)\n    point n(27, 31)\n"
         "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
         "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
         "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n  }\n" +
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

std::string hole(std::string_view name, std::string_view pattern, std::string_view more = "") {
  return "  op hole \"" + std::string(name) + "\" {\n    setup top\n    type drilled\n    diameter 4\n    pattern " +
         std::string(pattern) + "\n    depth 5\n" + std::string(more) + "  }\n";
}

// Face `name` is a cylinder of radius 2 whose axis passes through (x, y).
bool bore_at(const m::PartState& s, std::string_view name, double x, double y) {
  for (std::size_t f = 0; f < s.names.size(); ++f) {
    if (s.names[f] != name) continue;
    const cad::topo::Face& face = s.body.faces[f];
    if (face.surface.kind != cad::topo::SurfaceKind::cylinder) return false;
    const cad::geom::Cylinder& c = s.body.cylinders[face.surface.index];
    return std::fabs(c.frame.origin.x - x) < 1e-6 && std::fabs(c.frame.origin.y - y) < 1e-6 && std::fabs(c.radius - 2.0) < 1e-12;
  }
  return false;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty();
}

// The hole op (the fourth op: face_mill, row, s, hole) failed with `e`; nothing of it was kept.
bool failed(const Built& b, m::RunError e) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == 3u && b.r.run.error == e;
}

}  // namespace

CAD_TEST(along_a_line) {
  const Built b = build(hole("pin[1..4]", "along_curve(sketch(row), count: 4)"));
  CAD_REQUIRE(ok(b));
  const Names& n = b.r.state.names;
  CAD_REQUIRE(n.size() == 14u);
  CAD_CHECK(Names(n.begin() + 6, n.end()) == Names({"pin[1].bore", "pin[1].floor", "pin[2].bore", "pin[2].floor",
                                                    "pin[3].bore", "pin[3].floor", "pin[4].bore", "pin[4].floor"}));
  CAD_CHECK(bore_at(b.r.state, "pin[1].bore", 20, 30));
  CAD_CHECK(bore_at(b.r.state, "pin[2].bore", 40, 30));
  CAD_CHECK(bore_at(b.r.state, "pin[3].bore", 60, 30));
  CAD_CHECK(bore_at(b.r.state, "pin[4].bore", 80, 30));
  // A range from 3: the same places, numbered 3 to 6.
  const Built r = build(hole("pin[3..6]", "along_curve(sketch(row), count: 4)"));
  CAD_REQUIRE(ok(r));
  CAD_CHECK(bore_at(r.r.state, "pin[3].bore", 20, 30) && bore_at(r.r.state, "pin[6].bore", 80, 30));
}

CAD_TEST(around_a_slot) {
  // The slot runs from (30, 20) along e1 to (70, 20), round about (70, 30) to (70, 40), back along e3
  // and round about (30, 30). L = 80 + 20 pi; four holes, the third at (70, 40).
  const Built b = build(hole("ring[1..4]", "along_curve(sketch(s), count: 4)"));
  CAD_REQUIRE(ok(b));
  const double L = 80.0 + 20.0 * kPi;
  CAD_CHECK(bore_at(b.r.state, "ring[1].bore", 30, 20));
  CAD_CHECK(bore_at(b.r.state, "ring[2].bore", 30.0 + L / 4.0, 20));
  CAD_CHECK(bore_at(b.r.state, "ring[3].bore", 70, 40));
  CAD_CHECK(bore_at(b.r.state, "ring[4].bore", 70.0 - (3.0 * L / 4.0 - 40.0 - 10.0 * kPi), 40));
}

CAD_TEST(with_skip) {
  const Built b = build(hole("pin[1..4]", "along_curve(sketch(row), count: 4)", "    skip [2]\n"));
  CAD_REQUIRE(ok(b));
  const Names& n = b.r.state.names;
  CAD_CHECK(Names(n.begin() + 6, n.end()) ==
            Names({"pin[1].bore", "pin[1].floor", "pin[3].bore", "pin[3].floor", "pin[4].bore", "pin[4].floor"}));
  CAD_CHECK(bore_at(b.r.state, "pin[3].bore", 60, 30));
}

CAD_TEST(other_patterns_still_work) {
  CAD_CHECK(ok(build(hole("p[1..2]", "points((20, 20), (40, 20))"))));
  CAD_CHECK(ok(build(hole("g[1..4]", "grid(origin: (20, 15), pitch: (30, 30), count: (2, 2))"))));
  CAD_CHECK(ok(build(hole("c[1..3]", "circular(center: (50, 30), radius: 15, count: 3)"))));
}

CAD_TEST(errors) {
  {  // along_curve's own error, named in the message, at the pattern statement.
    const Built b = build(hole("pin[1..2]", "along_curve(sketch(nope), count: 2)"));
    CAD_CHECK(failed(b, m::RunError::pattern) && b.r.run.pattern == m::PatternError::unknown_sketch &&
              b.tree.statements[b.r.run.stmt].keyword == "pattern" &&
              m::build_message(b.tree, b.r) == "op \"pin[1..2]\": pattern: unknown_sketch");
  }
  {
    const Built b = build(hole("pin[1..2]", "along_curve(sketch(row), count: 1)"));
    CAD_CHECK(failed(b, m::RunError::pattern) && b.r.run.pattern == m::PatternError::not_count);
  }
  {  // A pattern no reader takes is still unknown_pattern.
    const Built b = build(hole("pin[1..2]", "spiral(count: 2)"));
    CAD_CHECK(failed(b, m::RunError::pattern) && b.r.run.pattern == m::PatternError::unknown_pattern &&
              m::build_message(b.tree, b.r) == "op \"pin[1..2]\": pattern: unknown_pattern");
  }
  {  // The count is not the name's range.
    const Built b = build(hole("pin[1..3]", "along_curve(sketch(row), count: 4)"));
    CAD_CHECK(failed(b, m::RunError::count) && b.tree.statements[b.r.run.stmt].keyword == "pattern");
  }
}
