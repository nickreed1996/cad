// run_hole_skip_test.cpp — acceptance tests for T-226: the hole op leaves out the instances its
// `skip [...]` statement lists, without renumbering the others (SPEC §3.4.2; cad/model/run_hole.hpp,
// read_skip of T-224), through build_part.
//
// - a grid and a bolt circle with instances skipped: the others keep their numbers and places, and
//   the skipped ones have no faces; a range that does not start at 1; no skip statement: as before;
// - a skipped instance is not cut at all: one that could not be cut does not fail the op;
// - errors, each at the skip statement (and element) it names, with no hole kept: read_skip's own
//   errors; the pattern's errors and the count come first; a hole that fails is still reported
//   with its own number.
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <algorithm>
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

// The op `hole "<name>"`, drilled 6 in diameter and 10 deep, with the pattern on line 13 and `rest`
// (the skip statement, on line 15 when it is one line) after the depth.
std::string hole(std::string_view name, std::string_view pattern, std::string_view rest = "") {
  return "  op hole \"" + std::string(name) + "\" {\n"   // 9
         "    setup top\n"                               // 10
         "    type drilled\n    diameter 6\n"            // 11, 12
         "    pattern " + std::string(pattern) + "\n"    // 13
         "    depth 10\n" +                              // 14
         std::string(rest) +                             // 15: `    skip [...]`, the list at column 10
         "  }\n";
}

const char* kGrid = "grid(origin: (20, 15), pitch: (30, 30), count: (3, 2))";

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

// No face of the part is named `<prefix>...`.
bool none_named(const m::PartState& s, std::string_view prefix) {
  return std::none_of(s.names.begin(), s.names.end(),
                      [&](const std::string& n) { return n.rfind(prefix, 0) == 0; });
}

// The build failed in the hole op (op index 1) with RunError::pattern and pattern error `e`, at a
// `skip` statement on `line`; no hole was kept.
bool failed(const Built& b, m::PatternError e, std::uint32_t line = 15) {
  if (!b.parsed || b.r.error != m::BuildError::op || b.r.op != 1u) return false;
  if (b.r.run.error != m::RunError::pattern || b.r.run.pattern != e) return false;
  if (b.r.run.stmt >= b.tree.statements.size()) return false;
  const l::Statement& st = b.tree.statements[b.r.run.stmt];
  if (st.keyword != "skip" || st.line != line) return false;
  return none_named(b.r.state, "m[") && b.r.state.names.size() == 6u && b.r.run.instance == 0u;
}

// The expression the failure names is on line 15 at `column`.
bool expr_at(const Built& b, std::uint32_t column) {
  const l::ExprId e = b.r.run.expr;
  return e != 0u && e < b.tree.exprs.size() && b.tree.exprs[e].line == 15u && b.tree.exprs[e].column == column;
}

}  // namespace

CAD_TEST(grid_with_two_skipped) {
  // Six places, row-major: (20, 15), (50, 15), (80, 15), (20, 45), (50, 45), (80, 45).
  const Built b = build(hole("m[1..6]", kGrid, "    skip [2, 5]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
  const m::PartState& s = b.r.state;
  CAD_REQUIRE(s.names.size() == 14u && s.body.faces.size() == 14u);
  CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
            Names({"m[1].bore", "m[1].floor", "m[3].bore", "m[3].floor", "m[4].bore", "m[4].floor", "m[6].bore",
                   "m[6].floor"}));
  // The others are where they would be with nothing skipped.
  CAD_CHECK(bore_at(s, "m[1].bore", 20.0, 15.0) && bore_at(s, "m[3].bore", 80.0, 15.0));
  CAD_CHECK(bore_at(s, "m[4].bore", 20.0, 45.0) && bore_at(s, "m[6].bore", 80.0, 45.0));
  CAD_CHECK(none_named(s, "m[2]") && none_named(s, "m[5]"));
  CAD_CHECK(cad::topo::check_topology(s.body).empty());
  // The order written does not matter, and the statement may come before the pattern.
  const Built c = build("  op hole \"m[1..6]\" {\n    skip [5, 2]\n    setup top\n    type drilled\n    diameter 6\n"
                        "    pattern " + std::string(kGrid) + "\n    depth 10\n  }\n");
  CAD_REQUIRE(c.parsed && c.r.error == m::BuildError::none);
  CAD_CHECK(c.r.state.names == s.names);
}

CAD_TEST(first_last_and_all_but_one) {
  Built b = build(hole("m[1..6]", kGrid, "    skip [1]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 16u);
  CAD_CHECK(b.r.state.names[6] == "m[2].bore" && bore_at(b.r.state, "m[2].bore", 50.0, 15.0) &&
            none_named(b.r.state, "m[1]"));
  b = build(hole("m[1..6]", kGrid, "    skip [6]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 16u);
  CAD_CHECK(b.r.state.names[15] == "m[5].floor" && bore_at(b.r.state, "m[5].bore", 50.0, 45.0) &&
            none_named(b.r.state, "m[6]"));
  b = build(hole("m[1..6]", kGrid, "    skip [1, 2, 3, 5, 6]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
  CAD_CHECK(Names(b.r.state.names.begin() + 6, b.r.state.names.end()) == Names({"m[4].bore", "m[4].floor"}));
  CAD_CHECK(bore_at(b.r.state, "m[4].bore", 20.0, 45.0));
  // No skip statement: all six, as before.
  b = build(hole("m[1..6]", kGrid));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 18u);
}

CAD_TEST(the_numbers_are_the_names) {
  // A range from 3: the numbers in the list are the instances' own, so 4 is the second place.
  Built b = build(hole("m[3..8]", kGrid, "    skip [4, 8]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
  const m::PartState& s = b.r.state;
  CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
            Names({"m[3].bore", "m[3].floor", "m[5].bore", "m[5].floor", "m[6].bore", "m[6].floor", "m[7].bore",
                   "m[7].floor"}));
  CAD_CHECK(bore_at(s, "m[3].bore", 20.0, 15.0) && bore_at(s, "m[5].bore", 80.0, 15.0) &&
            bore_at(s, "m[7].bore", 50.0, 45.0));
  // ... and a number below the range is not an instance.
  b = build(hole("m[3..8]", kGrid, "    skip [2]\n"));
  CAD_CHECK(failed(b, m::PatternError::not_index) && expr_at(b, 11));
  // A bolt circle, counter-clockwise from +X: (70, 30), (50, 50), (30, 30), (50, 10).
  b = build(hole("m[1..4]", "circular(center: (50, 30), radius: 20, count: 4)", "    skip [3]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 12u);
  CAD_CHECK(bore_at(b.r.state, "m[1].bore", 70.0, 30.0) && bore_at(b.r.state, "m[2].bore", 50.0, 50.0) &&
            bore_at(b.r.state, "m[4].bore", 50.0, 10.0) && none_named(b.r.state, "m[3]"));
}

CAD_TEST(a_skipped_instance_is_not_cut) {
  // The third place of each row is off the part (x = 110): the op fails there ...
  const char* wide = "grid(origin: (20, 15), pitch: (45, 30), count: (3, 2))";
  Built b = build(hole("m[1..6]", wide));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == m::RunError::recess);
  CAD_CHECK(b.r.run.instance == 3u);
  // ... unless those two are skipped.
  b = build(hole("m[1..6]", wide, "    skip [3, 6]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 14u);
  CAD_CHECK(bore_at(b.r.state, "m[2].bore", 65.0, 15.0) && bore_at(b.r.state, "m[5].bore", 65.0, 45.0));
  // Skipping only the first of them: the other still fails, under its own number, and nothing is kept.
  b = build(hole("m[1..6]", wide, "    skip [3]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == m::RunError::recess);
  CAD_CHECK(b.r.run.instance == 6u && b.r.state.names.size() == 6u);
  CAD_CHECK(b.tree.statements[b.r.run.stmt].keyword == "op");
  b = build(hole("m[3..8]", wide, "    skip [5]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == m::RunError::recess);
  CAD_CHECK(b.r.run.instance == 8u);
}

CAD_TEST(skip_errors) {
  // read_skip's errors come back as RunError::pattern at the skip statement.
  Built b = build(hole("m[1..6]", kGrid, "    skip [7]\n"));
  CAD_CHECK(failed(b, m::PatternError::not_index) && expr_at(b, 11));
  b = build(hole("m[1..6]", kGrid, "    skip [1, 0]\n"));
  CAD_CHECK(failed(b, m::PatternError::not_index) && expr_at(b, 14));
  b = build(hole("m[1..6]", kGrid, "    skip [2, 2]\n"));
  CAD_CHECK(failed(b, m::PatternError::repeated) && expr_at(b, 14));
  b = build(hole("m[1..6]", kGrid, "    skip [1, 2, 3, 4, 5, 6]\n"));
  CAD_CHECK(failed(b, m::PatternError::all_skipped) && expr_at(b, 10));
  b = build(hole("m[1..6]", kGrid, "    skip [nope]\n"));
  CAD_CHECK(failed(b, m::PatternError::eval) && expr_at(b, 11));
  b = build(hole("m[1..6]", kGrid, "    skip 2\n"));
  CAD_CHECK(failed(b, m::PatternError::bad_form) && b.r.run.expr == 0u);
  b = build(hole("m[1..6]", kGrid, "    skip [1]\n    skip [2]\n"));
  CAD_CHECK(failed(b, m::PatternError::duplicate, 16) && b.r.run.expr == 0u);
  // An op with no range is one instance, number 1: skipping it skips everything, and 2 is no instance.
  b = build(hole("m", "grid(origin: (20, 15), pitch: (30, 30), count: (1, 1))", "    skip [1]\n"));
  CAD_CHECK(failed(b, m::PatternError::all_skipped));
  b = build(hole("m", "grid(origin: (20, 15), pitch: (30, 30), count: (1, 1))", "    skip [2]\n"));
  CAD_CHECK(failed(b, m::PatternError::not_index));
  b = build(hole("m[4..4]", "grid(origin: (20, 15), pitch: (30, 30), count: (1, 1))", "    skip [4]\n"));
  CAD_CHECK(failed(b, m::PatternError::all_skipped));
}

CAD_TEST(earlier_steps_come_first) {
  // The pattern's own error, then the count against the range (all six places, skipped or not),
  // then the skip statement.
  Built b = build(hole("m[1..6]", "grid(origin: (20, 15), pitch: (30, 0), count: (3, 2))", "    skip [7]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == m::RunError::pattern);
  CAD_CHECK(b.r.run.pattern == m::PatternError::not_positive && b.tree.statements[b.r.run.stmt].keyword == "pattern");
  b = build(hole("m[1..4]", kGrid, "    skip [2, 5]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
  CAD_CHECK(b.r.run.error == m::RunError::count && b.tree.statements[b.r.run.stmt].keyword == "pattern");
  // Four names for six places with two skipped is still a count error: the range names every place.
  b = build(hole("m[1..5]", kGrid, "    skip [2]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
  CAD_CHECK(b.r.run.error == m::RunError::count);
  // Eight names for six places: skipping two names does not make the count fit either.
  b = build(hole("m[1..8]", kGrid, "    skip [7, 8]\n"));
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
  CAD_CHECK(b.r.run.error == m::RunError::count);
  // A bad depth comes before the pattern and the skip.
  b = build("  op hole \"m[1..6]\" {\n    setup top\n    type drilled\n    diameter 6\n    pattern " + std::string(kGrid) +
            "\n    depth 0\n    skip [7]\n  }\n");
  CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
  CAD_CHECK(b.r.run.error == m::RunError::argument);
  // The skip statement is read before any hole is cut: a bad list is reported, not the hole that
  // would fail.
  b = build(hole("m[1..6]", "grid(origin: (20, 15), pitch: (45, 30), count: (3, 2))", "    skip [3, 9]\n"));
  CAD_CHECK(failed(b, m::PatternError::not_index) && expr_at(b, 14));
}
