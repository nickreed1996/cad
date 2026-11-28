// sketch_tangent_test.cpp — acceptance tests for T-388: collect_sketch_constraints reads
// `radius <arc> <length>` and `tangent <element> <element>` (cad/model/sketch_constraints.hpp; D-055).
//
// - radius: a `distance` row from the arc's center to its first end;
// - tangent of a line and an arc: a `perpendicular` row between the line and center→P, P the shared
//   end; of two arcs: a `parallel` row between c1→P and c2→P; a is the mean of the drawn lengths;
// - what is refused, with the statement and the expression at fault: a wrong form, an unknown element,
//   a line where an arc is needed, no arc at all, the same element twice, not exactly one shared end,
//   a line that is the arc's own radius, two arcs about one center, zero lengths;
// - a slot drawn roughly with tangent arcs and a radius solves to the slot it says.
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
#include "cad/model/eval.hpp"
#include "cad/model/params.hpp"
#include "cad/model/sketch_points.hpp"
#include "cad/model/sketch_solved.hpp"
#include "cad/model/units.hpp"
#include "cad/sketch/constraints.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SketchConstraintsError;
using K = cad::sketch::ConstraintKind;
using m::EvalError;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::SketchConstraintsResult r;
  m::SolvedSketch solved;
  bool parsed = false;
};

// Points on lines 4 to 10, elements on 11 to 16; `body` starts on line 17.
//   a (0, 0) 0, b (30, 0) 1, c (30, 20) 2, d (0, 20) 3, m (30, 10) 4, n (0, 10) 5, k (15, 10) 6
//   e1 = line a b; e2 = arc b c m; e3 = line c d; e4 = arc d a n; e5 = line a c; e6 = arc a b k
// The arc rows are constraints 0 (e2, line 12), 1 (e4, line 14) and the one of e6 (line 16) comes
// after e5: constraint 2.
const char* const kGeometry =
    "    point a(0, 0)\n    point b(30, 0)\n    point c(30, 20)\n    point d(0, 20)\n    point m(30, 10)\n"
    "    point n(0, 10)\n    point k(15, 10)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n    line a c\n    arc a b k\n";
constexpr std::uint32_t kBody = 17;
constexpr std::size_t kArcRows = 3;

Read read(std::string_view body, std::string_view head = "  units mm\n", const char* geometry = kGeometry) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src =
      "part \"p\" {\n" + std::string(head) + "  op sketch \"s\" {\n" + std::string(geometry) + std::string(body) + "  }\n}\n";
  if (!l::parse_file(l::tokenize(src), out.tree, d) || out.tree.statements.empty()) return out;
  l::StmtId op = 0;
  bool found = false;
  for (const l::StmtId id : out.tree.statements[out.tree.root].body) {
    if (out.tree.statements[id].keyword == "op") {
      op = id;
      found = true;
    }
  }
  if (!found) return out;
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  if (p.error != m::ParamError::none) return out;
  const std::span<const m::Param> params(p.params.data(), p.params.size());
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  const m::SketchPointsResult g = m::collect_sketch_points(out.tree, op, params, factor);
  if (g.error != m::SketchPointsError::none) return out;
  out.r = m::collect_sketch_constraints(out.tree, op, g.points, g.lines, params, factor);
  out.solved = m::solve_sketch(out.tree, op, params, factor, 1e-9, 100, 1e-6);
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
        double a, std::string_view keyword, std::uint32_t line) {
  if (i >= x.r.constraints.size() || i >= x.r.stmts.size()) return false;
  const cad::sketch::Constraint& k = x.r.constraints[i];
  const l::Statement& st = x.tree.statements[x.r.stmts[i]];
  return k.kind == kind && k.p == p && k.q == q && k.s == s && k.t == t && same(k.a, a) && same(k.b, 0.0) &&
         same(k.c, 0.0) && st.keyword == keyword && st.line == line;
}

bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "", EvalError ee = EvalError::none) {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.constraints.empty() || !x.r.stmts.empty() || x.r.eval.error != ee) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

double hyp(double dx, double dy) { return std::sqrt(dx * dx + dy * dy); }

bool near(double a, double b) { return std::fabs(a - b) < 1e-7; }

bool at(const Read& x, std::size_t i, double u, double v) {
  return i < x.solved.points.size() && near(x.solved.points[i].mm[0], u) && near(x.solved.points[i].mm[1], v);
}

}  // namespace

CAD_TEST(radius) {
  CAD_CHECK(static_cast<int>(E::not_an_arc) == 14 && static_cast<int>(E::not_touching) == 15 &&
            static_cast<int>(E::same_center) == 16);
  {
    const Read x = read("    radius e2 10\n    radius e4 5mm\n");
    CAD_REQUIRE(ok(x, kArcRows + 2));
    CAD_CHECK(is(x, 3, K::distance, 4, 1, 0, 0, 10.0, "radius", kBody));
    CAD_CHECK(is(x, 4, K::distance, 5, 3, 0, 0, 5.0, "radius", kBody + 1));
  }
  {  // A length in the file's unit and from parameters.
    const Read x = read("    radius e6 r / 2\n", "  units in\n  param r = 1\n");
    CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.constraints.size() == kArcRows + 1);
    // the radius statement is on line kBody + 1 here (one more head line)
    CAD_CHECK(is(x, 3, K::distance, 6, 0, 0, 0, 12.7, "radius", kBody + 1));
  }
  // The form.
  CAD_CHECK(fails(read("    radius e2\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    radius e2 10 20\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    radius e2 = 10\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    radius e2 10 = 3\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    radius e2 10 {\n    }\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    radius b 10\n"), E::bad_form, kBody, "b"));
  CAD_CHECK(fails(read("    radius 10 e2\n"), E::bad_form, kBody, "10"));
  // The element: known, and an arc — before the length is looked at.
  CAD_CHECK(fails(read("    radius e9 10\n"), E::unknown_line, kBody, "e9"));
  CAD_CHECK(fails(read("    radius e1 10\n"), E::not_an_arc, kBody, "e1"));
  CAD_CHECK(fails(read("    radius e5 nope\n"), E::not_an_arc, kBody, "e5"));
  // The length, as for distance.
  CAD_CHECK(fails(read("    radius e2 nope\n"), E::eval, kBody, "nope", EvalError::unknown_name));
  CAD_CHECK(fails(read("    radius e2 30deg\n"), E::not_length, kBody, "30deg"));
  CAD_CHECK(fails(read("    radius e2 0\n"), E::not_positive, kBody, "0"));
  CAD_CHECK(fails(read("    radius e2 1mm - 3mm\n"), E::not_positive, kBody, "1mm - 3mm"));
  // finite in the file's unit, infinite in mm
  CAD_CHECK(fails(read("    radius e2 1e308\n", "  units in\n"), E::not_positive, kBody, "1e+308"));
}

CAD_TEST(tangent_rows) {
  {  // A line and an arc, either order: perpendicular between the line and center→P.
    const Read x = read("    tangent e1 e2\n    tangent e2 e1\n    tangent e3 e2\n    tangent e4 e1\n");
    CAD_REQUIRE(ok(x, kArcRows + 4));
    const double l1 = (hyp(30.0 - 0.0, 0.0 - 0.0) + hyp(30.0 - 30.0, 0.0 - 10.0)) / 2.0;
    CAD_CHECK(is(x, 3, K::perpendicular, 0, 1, 4, 1, l1, "tangent", kBody));
    CAD_CHECK(is(x, 4, K::perpendicular, 0, 1, 4, 1, l1, "tangent", kBody + 1));
    const double l3 = (hyp(0.0 - 30.0, 20.0 - 20.0) + hyp(30.0 - 30.0, 20.0 - 10.0)) / 2.0;
    CAD_CHECK(is(x, 5, K::perpendicular, 2, 3, 4, 2, l3, "tangent", kBody + 2));
    const double l4 = (hyp(30.0 - 0.0, 0.0 - 0.0) + hyp(0.0 - 0.0, 0.0 - 10.0)) / 2.0;
    CAD_CHECK(is(x, 6, K::perpendicular, 0, 1, 5, 0, l4, "tangent", kBody + 3));
  }
  {  // A line and an arc where the line's length and the radius differ: the diagonal e5 and e6 at a.
    const Read x = read("    tangent e6 e5\n");
    CAD_REQUIRE(ok(x, kArcRows + 1));
    const double len = (hyp(30.0 - 0.0, 20.0 - 0.0) + hyp(0.0 - 15.0, 0.0 - 10.0)) / 2.0;
    CAD_CHECK(is(x, 3, K::perpendicular, 0, 2, 6, 0, len, "tangent", kBody));
  }
  {  // Two arcs: parallel between c1→P and c2→P, in the order the arcs are named.
    const Read x = read("    tangent e4 e6\n    tangent e6 e4\n    tangent e6 e2\n");
    CAD_REQUIRE(ok(x, kArcRows + 3));
    const double la = (hyp(0.0 - 0.0, 0.0 - 10.0) + hyp(0.0 - 15.0, 0.0 - 10.0)) / 2.0;
    const double lb = (hyp(0.0 - 15.0, 0.0 - 10.0) + hyp(0.0 - 0.0, 0.0 - 10.0)) / 2.0;
    CAD_CHECK(is(x, 3, K::parallel, 5, 0, 6, 0, la, "tangent", kBody));
    CAD_CHECK(is(x, 4, K::parallel, 6, 0, 5, 0, lb, "tangent", kBody + 1));
    const double lc = (hyp(30.0 - 15.0, 0.0 - 10.0) + hyp(30.0 - 30.0, 0.0 - 10.0)) / 2.0;
    CAD_CHECK(is(x, 5, K::parallel, 6, 1, 4, 1, lc, "tangent", kBody + 2));
  }
}

CAD_TEST(tangent_refusals) {
  // The form.
  CAD_CHECK(fails(read("    tangent e1\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    tangent e1 e2 e3\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    tangent e1 e2 = 1\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    tangent e1 e2 {\n    }\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read("    tangent a e2\n"), E::bad_form, kBody, "a"));
  CAD_CHECK(fails(read("    tangent e1 3\n"), E::bad_form, kBody, "3"));
  // Each name finished before the next.
  CAD_CHECK(fails(read("    tangent e9 3\n"), E::unknown_line, kBody, "e9"));
  CAD_CHECK(fails(read("    tangent e1 e9\n"), E::unknown_line, kBody, "e9"));
  // The same element twice comes before the arc test; two lines are not_an_arc at the second.
  CAD_CHECK(fails(read("    tangent e2 e2\n"), E::same_line, kBody, "e2"));
  CAD_CHECK(fails(read("    tangent e3 e3\n"), E::same_line, kBody, "e3"));
  CAD_CHECK(fails(read("    tangent e1 e3\n"), E::not_an_arc, kBody, "e3"));
  CAD_CHECK(fails(read("    tangent e5 e1\n"), E::not_an_arc, kBody, "e1"));
  // Not exactly one shared end: none, or both (e1 and e6 both run between a and b).
  CAD_CHECK(fails(read("    tangent e3 e6\n"), E::not_touching, kBody, "e6"));
  CAD_CHECK(fails(read("    tangent e2 e4\n"), E::not_touching, kBody, "e4"));
  CAD_CHECK(fails(read("    tangent e1 e6\n"), E::not_touching, kBody, "e6"));
  CAD_CHECK(fails(read("    tangent e6 e1\n"), E::not_touching, kBody, "e1"));
  // e5 (a c) and e2 (b c about m) share the end c.
  CAD_CHECK(ok(read("    tangent e5 e2\n"), kArcRows + 1));
  // An arc's center is not one of its ends: a line from m to d touches e2 nowhere.
  CAD_CHECK(fails(read("    line m d\n    tangent e7 e2\n"), E::not_touching, kBody + 1, "e2"));
  // A line from the arc's center to the shared end is the radius itself: same_line at the second.
  CAD_CHECK(fails(read("    line m c\n    tangent e7 e2\n"), E::same_line, kBody + 1, "e2"));
  CAD_CHECK(fails(read("    line c m\n    tangent e2 e7\n"), E::same_line, kBody + 1, "e7"));
  // Two arcs about the same center sharing an end: same_center at the second.
  CAD_CHECK(fails(read("    point q(40, 10)\n    arc c q m\n    tangent e2 e7\n"), E::same_center, kBody + 2, "e7"));
  // Zero lengths: a line drawn as a point at P and a center drawn on P.
  const char* const kZero =
      "    point z1(5, 5)\n    point z2(5, 5)\n    point z3(5, 5)\n    point z4(9, 5)\n    point z5(1, 5)\n"
      "    arc z1 z4 z2\n    line z3 z1\n    arc z5 z1 z3\n    line z4 z5\n";
  // e7 = arc z1 z4 about z2 (center on z1), e8 = line z3 z1 (length 0), e9 = arc z5 z1 about z3
  // (center on z1), e10 = line z4 z5 (length 8, touching e7 at z4 only).
  CAD_CHECK(fails(read(std::string(kZero) + "    tangent e8 e7\n"), E::zero_lines, kBody + 9));
  CAD_CHECK(fails(read(std::string(kZero) + "    tangent e7 e9\n"), E::zero_lines, kBody + 9));
  CAD_CHECK(ok(read(std::string(kZero) + "    tangent e10 e7\n"), kArcRows + 3));
}

CAD_TEST(a_slot_solves) {
  // A slot 40 x 20 drawn roughly: two lines, two half-round ends tangent to both, one radius.
  const char* const kSlot =
      "    point a(1, 0)\n    point b(39, 1)\n    point c(41, 19)\n    point d(-1, 21)\n"
      "    point m(43, 9)\n    point n(-2, 11)\n"
      "    line a b\n    arc b c m\n    line c d\n    arc d a n\n";
  const Read x = read("    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
                      "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n",
                      "  units mm\n", kSlot);
  CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.constraints.size() == 11u);
  CAD_REQUIRE(x.solved.error == m::SolvedSketchError::none);
  CAD_CHECK(at(x, 0, 1.0, 0.0) && at(x, 1, 41.0, 0.0) && at(x, 2, 41.0, 20.0) && at(x, 3, 1.0, 20.0));
  CAD_CHECK(at(x, 4, 41.0, 10.0) && at(x, 5, 1.0, 10.0));
  // Fully placed: no free coordinate.
  CAD_CHECK(x.solved.free.empty());
  // Without the radius the slot's width is free. (`equal e1 e3` in place of `horizontal e3` would leave
  // the top line free to tilt round the right arc.)
  const Read y = read("    fix a\n    horizontal e1\n    distance e1 40\n"
                      "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n",
                      "  units mm\n", kSlot);
  CAD_REQUIRE(y.parsed && y.solved.error == m::SolvedSketchError::none);
  CAD_CHECK(!y.solved.free.empty());
}
