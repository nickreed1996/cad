// sketch_line_constraints_reader_test.cpp — acceptance tests for T-384: the statements `parallel`,
// `perpendicular`, `equal` and `angle` of an `op sketch` block read as constraints
// (cad/model/sketch_constraints.hpp: collect_sketch_constraints; D-054).
//
// - each statement names two lines; the constraint holds the first line's points as p, q and the
//   second's as s, t, in each line's own order;
// - a, the length L, is the mean of the two lines' drawn lengths in mm; an angle's b and c are the
//   cosine and sine of the angle in radians;
// - what is refused, with the statement and the expression at fault: a wrong form, a line that is not
//   there, the same line twice, an angle that does not evaluate, is not an angle or is not strictly
//   between 0 and 180 degrees, two lines both drawn with zero length.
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
  bool parsed = false;
};

// Eight points and eight lines on lines 4 to 19 of the file when the head is one line; `body` starts
// on line 20.
//   a (0, 0), b (30, 0), c (30, 40), d (0, 40), z1 = z2 = (7, 7), z3 = z4 = (9, 9)
//   e1 = a b (30 long), e2 = b c (40), e3 = c d (30), e4 = d a (40), e5 = b a (e1 the other way),
//   e6 = a c (50), e7 = z1 z2 (0), e8 = z3 z4 (0)
const char* const kGeometry =
    "    point a(0, 0)\n    point b(30, 0)\n    point c(30, 40)\n    point d(0, 40)\n"
    "    point z1(7, 7)\n    point z2(7, 7)\n    point z3(9, 9)\n    point z4(9, 9)\n"
    "    line a b\n    line b c\n    line c d\n    line d a\n    line b a\n    line a c\n    line z1 z2\n    line z3 z4\n";
const char* const kMm = "  units mm\n";
constexpr std::uint32_t kBody = 20;

Read read(std::string_view head, std::string_view body) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src =
      "part \"p\" {\n" + std::string(head) + "  op sketch \"s\" {\n" + kGeometry + std::string(body) + "  }\n}\n";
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
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  if (p.error != m::ParamError::none) return out;
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  const std::span<const m::Param> params(p.params.data(), p.params.size());
  const m::SketchPointsResult g = m::collect_sketch_points(out.tree, op, params, factor);
  if (g.error != m::SketchPointsError::none || g.points.size() != 8u || g.lines.size() != 8u) return out;
  out.r = m::collect_sketch_constraints(out.tree, op, g.points, g.lines, params, factor);
  out.parsed = true;
  return out;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool ok(const Read& x, std::size_t count) {
  return x.parsed && x.r.error == E::none && x.r.constraints.size() == count && x.r.stmts.size() == count &&
         x.r.stmt == 0u && x.r.expr == 0u && x.r.eval.error == EvalError::none;
}

// Constraint i of a line kind: every field bit for bit, and the keyword and line of its statement.
bool is(const Read& x, std::size_t i, K kind, std::uint32_t p, std::uint32_t q, std::uint32_t s, std::uint32_t t,
        double a, double b, double c, std::string_view keyword, std::uint32_t line) {
  if (i >= x.r.constraints.size() || i >= x.r.stmts.size()) return false;
  const cad::sketch::Constraint& k = x.r.constraints[i];
  const l::Statement& st = x.tree.statements[x.r.stmts[i]];
  return k.kind == kind && k.p == p && k.q == q && k.s == s && k.t == t && same(k.a, a) && same(k.b, b) &&
         same(k.c, c) && st.keyword == keyword && st.line == line;
}

bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "", EvalError ee = EvalError::none) {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.constraints.empty() || !x.r.stmts.empty() || x.r.eval.error != ee) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

const double kDeg = 0.017453292519943295;

}  // namespace

CAD_TEST(the_new_error_values) {
  CAD_CHECK(static_cast<int>(E::not_positive) == 8);
  CAD_CHECK(static_cast<int>(E::same_line) == 9 && static_cast<int>(E::not_angle) == 10 &&
            static_cast<int>(E::bad_angle) == 11 && static_cast<int>(E::zero_lines) == 12);
}

CAD_TEST(each_statement) {
  {
    const Read x = read(kMm, "    parallel e1 e3\n    perpendicular e1 e2\n    equal e2 e4\n");
    CAD_REQUIRE(ok(x, 3));
    CAD_CHECK(is(x, 0, K::parallel, 0, 1, 2, 3, 30.0, 0.0, 0.0, "parallel", kBody));
    CAD_CHECK(is(x, 1, K::perpendicular, 0, 1, 1, 2, 35.0, 0.0, 0.0, "perpendicular", kBody + 1));
    CAD_CHECK(is(x, 2, K::equal, 1, 2, 3, 0, 40.0, 0.0, 0.0, "equal", kBody + 2));
  }
  {  // The angle: L from e1 (30) and e6 (50); cos and sin of the angle in radians.
    const Read x = read(kMm, "    angle e1 e6 30deg\n    angle e6 e1 0.5rad\n");
    CAD_REQUIRE(ok(x, 2));
    CAD_CHECK(is(x, 0, K::angle, 0, 1, 0, 2, 40.0, std::cos(30.0 * kDeg), std::sin(30.0 * kDeg), "angle", kBody));
    CAD_CHECK(is(x, 1, K::angle, 0, 2, 0, 1, 40.0, std::cos(0.5), std::sin(0.5), "angle", kBody + 1));
  }
  {  // Each line in its own order: e5 is b a.
    const Read x = read(kMm, "    perpendicular e5 e2\n    parallel e3 e5\n");
    CAD_REQUIRE(ok(x, 2));
    CAD_CHECK(is(x, 0, K::perpendicular, 1, 0, 1, 2, 35.0, 0.0, 0.0, "perpendicular", kBody));
    CAD_CHECK(is(x, 1, K::parallel, 2, 3, 1, 0, 30.0, 0.0, 0.0, "parallel", kBody + 1));
  }
  {  // One line drawn as a point is fine: L is half the other's length.
    const Read x = read(kMm, "    parallel e1 e7\n    equal e8 e6\n");
    CAD_REQUIRE(ok(x, 2));
    CAD_CHECK(is(x, 0, K::parallel, 0, 1, 4, 5, 15.0, 0.0, 0.0, "parallel", kBody));
    CAD_CHECK(is(x, 1, K::equal, 6, 7, 0, 2, 25.0, 0.0, 0.0, "equal", kBody + 1));
  }
  {  // In order with the older kinds; the same statement twice is kept twice.
    const Read x = read(kMm, "    fix a\n    parallel e1 e3\n    distance e1 30\n    parallel e1 e3\n");
    CAD_REQUIRE(ok(x, 4));
    CAD_CHECK(x.r.constraints[0].kind == K::fixed && x.r.constraints[2].kind == K::distance);
    CAD_CHECK(is(x, 3, K::parallel, 0, 1, 2, 3, 30.0, 0.0, 0.0, "parallel", kBody + 3));
    // The older kinds leave the new fields at zero.
    CAD_CHECK(x.r.constraints[2].s == 0u && x.r.constraints[2].t == 0u && same(x.r.constraints[2].c, 0.0));
  }
}

CAD_TEST(units_and_params) {
  {  // Inches: L is in mm, from the drawn positions in mm (30 in and 40 in).
    const Read x = read("  units in\n", "    perpendicular e1 e2\n");
    CAD_REQUIRE(ok(x, 1));
    CAD_CHECK(is(x, 0, K::perpendicular, 0, 1, 1, 2, 889.0, 0.0, 0.0, "perpendicular", kBody));
  }
  {  // An angle from a parameter; an angle in any of the file's units is the same angle.
    const Read x = read("  units in\n  param th = 45deg\n", "    angle e1 e2 th\n    angle e1 e2 th * 2 / 3\n");
    CAD_REQUIRE(ok(x, 2));
    CAD_CHECK(is(x, 0, K::angle, 0, 1, 1, 2, 889.0, std::cos(45.0 * kDeg), std::sin(45.0 * kDeg), "angle", kBody + 1));
    const double th = 45.0 * kDeg * 2.0 / 3.0;
    CAD_CHECK(std::fabs(x.r.constraints[1].b - std::cos(th)) < 1e-15 && std::fabs(x.r.constraints[1].c - std::sin(th)) < 1e-15);
  }
  {  // Just inside the range: 179deg and a small angle.
    const Read x = read(kMm, "    angle e1 e2 179deg\n    angle e1 e2 0.001deg\n");
    CAD_CHECK(ok(x, 2) && x.r.constraints[0].b < -0.99 && x.r.constraints[1].c > 0.0);
  }
}

CAD_TEST(wrong_forms) {
  // Lines only, two of them; an angle needs its angle and the others take none.
  CAD_CHECK(fails(read(kMm, "    parallel a b\n"), E::bad_form, kBody, "a"));
  CAD_CHECK(fails(read(kMm, "    parallel e1 b\n"), E::bad_form, kBody, "b"));
  CAD_CHECK(fails(read(kMm, "    equal e1 3\n"), E::bad_form, kBody, "3"));
  CAD_CHECK(fails(read(kMm, "    parallel e1\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read(kMm, "    perpendicular e1 e2 e3\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read(kMm, "    equal e1 e2 5\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read(kMm, "    angle e1 e2\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read(kMm, "    angle e1 e2 30deg 2\n"), E::bad_form, kBody));
  CAD_CHECK(fails(read(kMm, "    angle a e2 30deg\n"), E::bad_form, kBody, "a"));
  CAD_CHECK(fails(read(kMm, "    parallel e1 e3 {\n    }\n"), E::bad_form, kBody));
  // D-051: a sign after a name joins it, so `-30deg` makes two arguments.
  CAD_CHECK(fails(read(kMm, "    angle e1 e2 -30deg\n"), E::bad_form, kBody));
  // No such line; the first is looked at first.
  CAD_CHECK(fails(read(kMm, "    parallel e1 e9\n"), E::unknown_line, kBody, "e9"));
  CAD_CHECK(fails(read(kMm, "    parallel e9 e0\n"), E::unknown_line, kBody, "e9"));
  CAD_CHECK(fails(read(kMm, "    angle e1 e9 30deg\n"), E::unknown_line, kBody, "e9"));
  // The first error in file order stops the walk.
  CAD_CHECK(fails(read(kMm, "    fix a\n    parallel e1 e3\n    equal e2\n    parallel e1 e9\n"), E::bad_form, kBody + 2));
}

CAD_TEST(same_line) {
  CAD_CHECK(fails(read(kMm, "    parallel e1 e1\n"), E::same_line, kBody, "e1"));
  // Two lines between the same two points, in either order, are the same line.
  CAD_CHECK(fails(read(kMm, "    equal e1 e5\n"), E::same_line, kBody, "e5"));
  CAD_CHECK(fails(read(kMm, "    perpendicular e5 e1\n"), E::same_line, kBody, "e1"));
  CAD_CHECK(fails(read(kMm, "    angle e2 e2 30deg\n"), E::same_line, kBody, "e2"));
  // Before the angle is read.
  CAD_CHECK(fails(read(kMm, "    angle e2 e2 nope\n"), E::same_line, kBody, "e2"));
}

CAD_TEST(the_angle) {
  CAD_CHECK(fails(read(kMm, "    angle e1 e2 nope\n"), E::eval, kBody, "nope", EvalError::unknown_name));
  CAD_CHECK(fails(read(kMm, "    angle e1 e2 30\n"), E::not_angle, kBody, "30"));
  CAD_CHECK(fails(read(kMm, "    angle e1 e2 30mm\n"), E::not_angle, kBody, "30mm"));
  CAD_CHECK(fails(read("  units in\n", "    angle e1 e2 2\n"), E::not_angle, kBody, "2"));
  // 180deg and 3.141592653589793rad are both the double nearest pi.
  for (const char* bad : {"0deg", "180deg", "190deg", "360deg", "0rad", "0.5rad - 1rad", "3.141592653589793rad"})
    CAD_CHECK(fails(read(kMm, std::string("    angle e1 e2 ") + bad + "\n"), E::bad_angle, kBody, bad));
  // Not finite (the formatter writes the number back as 1e+308).
  CAD_CHECK(fails(read(kMm, "    angle e1 e2 1e308deg * 10\n"), E::bad_angle, kBody, "1e+308deg * 10"));
}

CAD_TEST(zero_lines) {
  CAD_CHECK(fails(read(kMm, "    parallel e7 e8\n"), E::zero_lines, kBody));
  CAD_CHECK(fails(read(kMm, "    fix a\n    equal e8 e7\n"), E::zero_lines, kBody + 1));
  // The angle is read first.
  CAD_CHECK(fails(read(kMm, "    angle e7 e8 0deg\n"), E::bad_angle, kBody, "0deg"));
  CAD_CHECK(fails(read(kMm, "    angle e7 e8 30deg\n"), E::zero_lines, kBody));
}
