// sketch_arc_constraints_test.cpp — acceptance tests for T-387: collect_sketch_constraints reads the
// `arc` statements of a sketch as the arc's own row, and refuses an arc where a line is needed
// (cad/model/sketch_constraints.hpp; D-055).
//
// - each `arc <from> <to> <center>` gives one `equal` row, center→from against center→to, with a the
//   mean of the two drawn radii, at the arc statement's place in file order;
// - both drawn radii zero is zero_lines; an arc statement with no arc element passed in is bad_form;
// - `horizontal`, `vertical`, the line form of `distance`, and the four line-to-line statements refuse
//   an arc as not_a_line, at the arc's name, in the order the arguments are resolved;
// - the arc's points are ordinary points everywhere a point is named.
#include "cad/model/sketch_constraints.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/sketch_points.hpp"
#include "cad/sketch/constraints.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SketchConstraintsError;
using K = cad::sketch::ConstraintKind;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::SketchPointsResult g;
  m::SketchConstraintsResult r;
  l::StmtId op = 0;
  bool parsed = false;
};

// Points on lines 4 to 7, elements on 8 to 11; `body` starts on line 12.
//   a (0, 0) 0, b (30, 0) 1, c (30, 40) 2, m (15, 0) 3
//   e1 = line a b; e2 = arc b a m (radii 15, 15); e3 = arc b c a (radii 30, 50); e4 = line c a
const char* const kGeometry =
    "    point a(0, 0)\n    point b(30, 0)\n    point c(30, 40)\n    point m(15, 0)\n"
    "    line a b\n    arc b a m\n    arc b c a\n    line c a\n";
constexpr std::uint32_t kBody = 12;

Read read(std::string_view body) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n  op sketch \"s\" {\n" + std::string(kGeometry) + std::string(body) + "  }\n}\n";
  if (!l::parse_file(l::tokenize(src), out.tree, d) || out.tree.statements.empty()) return out;
  bool found = false;
  for (const l::StmtId id : out.tree.statements[out.tree.root].body) {
    if (out.tree.statements[id].keyword == "op") {
      out.op = id;
      found = true;
    }
  }
  if (!found) return out;
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  if (p.error != m::ParamError::none) return out;
  const std::span<const m::Param> params(p.params.data(), p.params.size());
  out.g = m::collect_sketch_points(out.tree, out.op, params, 1.0);
  if (out.g.error != m::SketchPointsError::none) return out;
  out.r = m::collect_sketch_constraints(out.tree, out.op, out.g.points, out.g.lines, params, 1.0);
  out.parsed = true;
  return out;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool ok(const Read& x, std::size_t count) {
  return x.parsed && x.r.error == E::none && x.r.constraints.size() == count && x.r.stmts.size() == count &&
         x.r.stmt == 0u && x.r.expr == 0u;
}

// Constraint i: every field bit for bit, and the keyword and line of its statement.
bool is(const Read& x, std::size_t i, K kind, std::uint32_t p, std::uint32_t q, std::uint32_t s, std::uint32_t t,
        double a, double b, double c, std::string_view keyword, std::uint32_t line) {
  if (i >= x.r.constraints.size() || i >= x.r.stmts.size()) return false;
  const cad::sketch::Constraint& k = x.r.constraints[i];
  const l::Statement& st = x.tree.statements[x.r.stmts[i]];
  return k.kind == kind && k.p == p && k.q == q && k.s == s && k.t == t && same(k.a, a) && same(k.b, b) &&
         same(k.c, c) && st.keyword == keyword && st.line == line;
}

bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "") {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.constraints.empty() || !x.r.stmts.empty()) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

// The two arc rows of kGeometry.
bool arc_rows(const Read& x, std::size_t at) {
  return is(x, at, K::equal, 3, 1, 3, 0, 15.0, 0.0, 0.0, "arc", 9) &&
         is(x, at + 1, K::equal, 0, 1, 0, 2, 40.0, 0.0, 0.0, "arc", 10);
}

}  // namespace

CAD_TEST(the_arc_row) {
  {
    const Read x = read("");
    CAD_REQUIRE(ok(x, 2));
    CAD_CHECK(arc_rows(x, 0));
  }
  {  // In file order with the other constraints; the arc's points are points like any other.
    const Read x = read("    fix m\n    horizontal e1\n    distance e4 50\n    distance b m 15\n    coincident m a\n");
    CAD_REQUIRE(ok(x, 7));
    CAD_CHECK(arc_rows(x, 0));
    CAD_CHECK(is(x, 2, K::fixed, 3, 0, 0, 0, 15.0, 0.0, 0.0, "fix", kBody));
    CAD_CHECK(is(x, 3, K::horizontal, 0, 1, 0, 0, 0.0, 0.0, 0.0, "horizontal", kBody + 1));
    CAD_CHECK(is(x, 4, K::distance, 2, 0, 0, 0, 50.0, 0.0, 0.0, "distance", kBody + 2));
    CAD_CHECK(is(x, 5, K::distance, 1, 3, 0, 0, 15.0, 0.0, 0.0, "distance", kBody + 3));
    CAD_CHECK(is(x, 6, K::coincident, 3, 0, 0, 0, 0.0, 0.0, 0.0, "coincident", kBody + 4));
  }
  {  // An arc written after constraints: its row comes where it is written. q (0, 15) is point 4.
    const Read x = read("    fix a\n    point q(0, 15)\n    arc a q m\n    vertical e1\n");
    CAD_REQUIRE(ok(x, 5));
    CAD_CHECK(arc_rows(x, 0));
    CAD_CHECK(is(x, 2, K::fixed, 0, 0, 0, 0, 0.0, 0.0, 0.0, "fix", kBody));
    const double ux = 0.0 - 15.0;
    const double uy = 0.0 - 0.0;
    const double wx = 0.0 - 15.0;
    const double wy = 15.0 - 0.0;
    const double len = (std::sqrt(ux * ux + uy * uy) + std::sqrt(wx * wx + wy * wy)) / 2.0;
    CAD_CHECK(is(x, 3, K::equal, 3, 0, 3, 4, len, 0.0, 0.0, "arc", kBody + 2));
    CAD_CHECK(is(x, 4, K::vertical, 0, 1, 0, 0, 0.0, 0.0, 0.0, "vertical", kBody + 3));
  }
  {  // The radii are measured from the center to each end in mm, not along the chord; unequal drawn
     // radii give their mean. z (3, 4) about the origin w: radius 5; y (-8, 6): radius 10.
    const Read x = read("    point w(0, 0)\n    point z(3, 4)\n    point y(-8, 6)\n    arc z y w\n");
    CAD_REQUIRE(ok(x, 3));
    CAD_CHECK(is(x, 2, K::equal, 4, 5, 4, 6, 7.5, 0.0, 0.0, "arc", kBody + 3));
  }
  {  // One radius drawn as zero is fine; both are zero_lines at the arc, expr 0.
    const Read x = read("    point z1(7, 7)\n    point z2(7, 7)\n    point z3(9, 7)\n    arc z1 z2 z3\n");
    CAD_REQUIRE(ok(x, 3));
    CAD_CHECK(is(x, 2, K::equal, 6, 4, 6, 5, 2.0, 0.0, 0.0, "arc", kBody + 3));
    CAD_CHECK(ok(read("    point z1(7, 7)\n    point z2(9, 7)\n    point z3(9, 7)\n    arc z1 z2 z3\n"), 3));
    CAD_CHECK(fails(read("    point z1(7, 7)\n    point z2(7, 7)\n    point z3(7, 7)\n    arc z1 z2 z3\n"), E::zero_lines,
                    kBody + 3));
  }
}

CAD_TEST(an_arc_with_no_element) {
  // The arc statement's element must be among the lines passed in: none of them is bad_form, expr 0.
  Read x = read("");
  CAD_REQUIRE(x.parsed && x.g.lines.size() == 4u);
  const std::vector<m::SketchLine> lines_only{x.g.lines[0], x.g.lines[3]};
  const m::SketchConstraintsResult r = m::collect_sketch_constraints(x.tree, x.op, x.g.points, lines_only, {}, 1.0);
  CAD_CHECK(r.error == E::bad_form && x.tree.statements[r.stmt].line == 9u && r.expr == 0u && r.constraints.empty());
  // An element with that statement but no arc flag is not the arc either.
  std::vector<m::SketchLine> flag_off = x.g.lines;
  flag_off[1].arc = false;
  const m::SketchConstraintsResult r2 = m::collect_sketch_constraints(x.tree, x.op, x.g.points, flag_off, {}, 1.0);
  CAD_CHECK(r2.error == E::bad_form && x.tree.statements[r2.stmt].line == 9u && r2.expr == 0u);
  // The element is found by its statement, not by its place: the elements in another order read the same.
  const std::vector<m::SketchLine> shuffled{x.g.lines[2], x.g.lines[0], x.g.lines[3], x.g.lines[1]};
  const m::SketchConstraintsResult r3 = m::collect_sketch_constraints(x.tree, x.op, x.g.points, shuffled, {}, 1.0);
  CAD_CHECK(r3.error == E::none && r3.constraints.size() == 2u && r3.constraints[0].p == 3u && r3.constraints[0].q == 1u &&
            r3.constraints[0].t == 0u && r3.constraints[1].p == 0u && r3.constraints[1].t == 2u);
}

CAD_TEST(not_a_line) {
  CAD_CHECK(static_cast<int>(E::not_a_line) == 13);
  // The one-line forms.
  CAD_CHECK(fails(read("    horizontal e2\n"), E::not_a_line, kBody, "e2"));
  CAD_CHECK(fails(read("    vertical e3\n"), E::not_a_line, kBody, "e3"));
  CAD_CHECK(fails(read("    distance e2 10\n"), E::not_a_line, kBody, "e2"));
  // Before the length is looked at.
  CAD_CHECK(fails(read("    distance e3 nope\n"), E::not_a_line, kBody, "e3"));
  CAD_CHECK(fails(read("    distance e3 0\n"), E::not_a_line, kBody, "e3"));
  // An unknown element is still unknown_line; a line is fine.
  CAD_CHECK(fails(read("    horizontal e5\n"), E::unknown_line, kBody, "e5"));
  CAD_CHECK(ok(read("    horizontal e1\n    vertical e4\n    distance e4 50\n"), 5));
  // The line-to-line statements: each name resolved completely before the next.
  CAD_CHECK(fails(read("    parallel e1 e2\n"), E::not_a_line, kBody, "e2"));
  CAD_CHECK(fails(read("    parallel e2 e1\n"), E::not_a_line, kBody, "e2"));
  CAD_CHECK(fails(read("    perpendicular e3 e4\n"), E::not_a_line, kBody, "e3"));
  CAD_CHECK(fails(read("    equal e2 e3\n"), E::not_a_line, kBody, "e2"));
  CAD_CHECK(fails(read("    angle e1 e3 30deg\n"), E::not_a_line, kBody, "e3"));
  CAD_CHECK(fails(read("    angle e3 e1 nope\n"), E::not_a_line, kBody, "e3"));
  CAD_CHECK(fails(read("    parallel e2 e9\n"), E::not_a_line, kBody, "e2"));
  CAD_CHECK(fails(read("    parallel e9 e2\n"), E::unknown_line, kBody, "e9"));
  CAD_CHECK(fails(read("    parallel e1 3\n"), E::bad_form, kBody, "3"));
  CAD_CHECK(fails(read("    parallel e2 3\n"), E::not_a_line, kBody, "e2"));
  // The same arc twice is not_a_line, before same_line is looked at.
  CAD_CHECK(fails(read("    perpendicular e2 e2\n"), E::not_a_line, kBody, "e2"));
  CAD_CHECK(fails(read("    perpendicular e1 e1\n"), E::same_line, kBody, "e1"));
  // Two lines are fine.
  CAD_CHECK(ok(read("    perpendicular e1 e4\n    angle e4 e1 45deg\n"), 4));
  // The point forms are not affected: an arc's points may be named.
  CAD_CHECK(ok(read("    horizontal b m\n    vertical m a\n"), 4));
  // The first error in file order: an arc row that is fine, then the refusal.
  CAD_CHECK(fails(read("    fix a\n    horizontal e2\n    distance a b 0\n"), E::not_a_line, kBody + 1, "e2"));
  CAD_CHECK(fails(read("    distance a b 0\n    horizontal e2\n"), E::not_positive, kBody, "0"));
}
