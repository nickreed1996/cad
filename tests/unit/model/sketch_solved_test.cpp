// sketch_solved_test.cpp — acceptance tests for T-373: an `op sketch` block read and solved
// (cad/model/sketch_solved.hpp: solve_sketch; D-050, docs/algorithms/sketch.md).
//
// - the design note's rectangle: drawn roughly, solved exactly; names, lines and statements kept;
// - under-constrained: the free coordinates as columns (2 * point + 0 for u, + 1 for v), and points
//   nothing constrains exactly where they were drawn;
// - the errors of the two readers pass through with their statement and expression;
// - contradictory constraints: not_converged at the statement of the constraint that is worst;
// - a bad tolerance or pivot tolerance is bad_input; nothing is returned on any error.
#include "cad/model/sketch_solved.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SolvedSketchError;

namespace {

struct Run {
  l::SyntaxTree tree;
  m::SolvedSketch r;
  l::StmtId op = 0;
  bool parsed = false;
};

// A part with `head` at part level and one `op sketch` whose block is `body`, read and solved.
Run run(std::string_view head, std::string_view body, double tol = 1e-9, std::size_t max_iterations = 50,
        double min_pivot = 1e-6) {
  Run out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n" + std::string(head) + "  op sketch \"s\" {\n" + std::string(body) + "  }\n}\n";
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
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  if (p.error != m::ParamError::none) return out;
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  out.r = m::solve_sketch(out.tree, out.op, std::span<const m::Param>(p.params.data(), p.params.size()), factor, tol,
                          max_iterations, min_pivot);
  out.parsed = true;
  return out;
}

bool near(double a, double b, double tol = 1e-7) { return std::fabs(a - b) <= tol; }

bool point_near(const Run& x, std::size_t i, std::string_view name, double u, double v) {
  return i < x.r.points.size() && x.r.points[i].name == name && near(x.r.points[i].mm[0], u) && near(x.r.points[i].mm[1], v);
}

// An error: its kind, the line of the statement at fault, the text of the expression ("" for expr 0),
// and nothing else returned.
bool fails(const Run& x, E e, std::uint32_t line, std::string_view expr = "") {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.points.empty() || !x.r.lines.empty() || !x.r.free.empty()) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

const char* const kMm = "  units mm\n";  // the op is on line 3, its block starts on line 4

// The rectangle of the design note, lines 4 to 11 points and lines, 12 on constraints.
const char* const kRect =
    "    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n    point d(3, 30)\n"
    "    line a b\n    line b c\n    line c d\n    line d a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    distance a b 40\n    distance b c 30\n";

}  // namespace

CAD_TEST(rectangle) {
  const Run x = run(kMm, std::string(kRect) + "    vertical e4\n");
  CAD_REQUIRE(x.parsed && x.r.error == E::none);
  CAD_REQUIRE(x.r.points.size() == 4u && x.r.lines.size() == 4u);
  CAD_CHECK(point_near(x, 0, "a", 0.0, 0.0) && point_near(x, 1, "b", 40.0, 0.0));
  CAD_CHECK(point_near(x, 2, "c", 40.0, 30.0) && point_near(x, 3, "d", 0.0, 30.0));
  // Fully constrained; solved in a few steps; the largest residual left is within the tolerance.
  CAD_CHECK(x.r.free.empty());
  CAD_CHECK(x.r.iterations >= 1u && x.r.iterations <= 10u && x.r.worst <= 1e-9);
  // Lines and statements are the readers'.
  CAD_CHECK(x.r.lines[0].p == 0u && x.r.lines[0].q == 1u && x.r.lines[3].p == 3u && x.r.lines[3].q == 0u);
  CAD_CHECK(x.tree.statements[x.r.points[2].stmt].line == 6u && x.tree.statements[x.r.lines[1].stmt].line == 9u);
  CAD_CHECK(x.r.stmt == 0u && x.r.expr == 0u && x.r.points_error == m::SketchPointsError::none &&
            x.r.constraints_error == m::SketchConstraintsError::none);
}

CAD_TEST(units_and_params) {
  // Inches and a parameter: a 2 in by 1 in rectangle is 50.8 by 25.4 mm.
  const Run x = run("  units in\n  param w = 2\n",
                    "    point a(0, 0)\n    point b(1.9, 0.1)\n    point c(2.1, 0.9)\n"
                    "    line a b\n    line b c\n"
                    "    fix a\n    horizontal e1\n    vertical e2\n    distance e1 w\n    distance e2 w / 2\n");
  CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 3u);
  CAD_CHECK(point_near(x, 0, "a", 0.0, 0.0) && point_near(x, 1, "b", 50.8, 0.0) && point_near(x, 2, "c", 50.8, 25.4));
  CAD_CHECK(x.r.free.empty());
}

CAD_TEST(under_constrained) {
  {  // The rectangle without `vertical e4`: d may slide sideways. d is point 3, its u is column 6, and
     // it stays at the 3 it was drawn at.
    const Run x = run(kMm, kRect);
    CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 4u);
    CAD_CHECK(x.r.free == std::vector<std::size_t>({6}));
    CAD_CHECK(x.r.points[3].mm[0] == 3.0 && near(x.r.points[3].mm[1], 30.0));
    CAD_CHECK(point_near(x, 1, "b", 40.0, 0.0) && point_near(x, 2, "c", 40.0, 30.0));
  }
  {  // No constraints: nothing moves, every coordinate is free, no step is taken.
    const Run x = run(kMm, "    point a(1.5, -2)\n    point b(7, 0.1)\n    line a b\n");
    CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 2u && x.r.lines.size() == 1u);
    CAD_CHECK(x.r.points[0].mm[0] == 1.5 && x.r.points[0].mm[1] == -2.0 && x.r.points[1].mm[0] == 7.0 && x.r.points[1].mm[1] == 0.1);
    CAD_CHECK(x.r.free == std::vector<std::size_t>({0, 1, 2, 3}) && x.r.iterations == 0u && x.r.worst == 0.0);
  }
  {  // An empty sketch is a solved sketch with nothing in it.
    const Run x = run(kMm, "");
    CAD_CHECK(x.parsed && x.r.error == E::none && x.r.points.empty() && x.r.lines.empty() && x.r.free.empty());
  }
  {  // A lone distance: the points move apart along the line they were drawn on; one of the four
     // coordinates is tied, the other three are listed.
    const Run x = run(kMm, "    point a(0, 0)\n    point b(38, 0)\n    point z(5, 5)\n    distance a b 40\n");
    CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 3u);
    CAD_CHECK(point_near(x, 0, "a", -1.0, 0.0) && point_near(x, 1, "b", 39.0, 0.0));
    CAD_CHECK(x.r.points[2].mm[0] == 5.0 && x.r.points[2].mm[1] == 5.0);
    CAD_CHECK(x.r.free == std::vector<std::size_t>({1, 2, 3, 4, 5}));
  }
  {  // The matrix is taken at the SOLVED position. c is 6 from a and 4 from b, which are fixed 10
     // apart: the two circles touch at (6, 0), and there c can slide up and down to first order, so
     // c.v (column 5) is free. Where c was drawn, 3 above, nothing looked free.
    const Run x = run(kMm,
                      "    point a(0, 0)\n    point b(10, 0)\n    point c(6, 3)\n    fix a\n    fix b\n"
                      "    distance a c 6\n    distance b c 4\n",
                      1e-9, 200, 1e-3);
    CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 3u);
    CAD_CHECK(near(x.r.points[2].mm[0], 6.0, 1e-6) && std::fabs(x.r.points[2].mm[1]) < 1e-3);
    CAD_CHECK(x.r.free == std::vector<std::size_t>({5}));
  }
  {  // The pivot tolerance is the caller's: `distance a b 40` on a nearly vertical segment has a u
     // derivative of about 1e-4. With min_pivot 1e-6 that ties a.u; with 1e-2 it does not, and a.v is tied.
    const char* const body = "    point a(0, 0)\n    point b(0.004, 40)\n    distance a b 40\n";
    CAD_CHECK(run(kMm, body, 1e-9, 50, 1e-6).r.free == std::vector<std::size_t>({1, 2, 3}));
    CAD_CHECK(run(kMm, body, 1e-9, 50, 1e-2).r.free == std::vector<std::size_t>({0, 2, 3}));
  }
}

CAD_TEST(reader_errors) {
  {  // From the points and lines: the error, its statement and expression pass through.
    const Run x = run(kMm, "    point a(0, 0)\n    point a(1, 1)\n    fix a\n");
    CAD_CHECK(fails(x, E::points, 5, "a") && x.r.points_error == m::SketchPointsError::duplicate_point &&
              x.r.constraints_error == m::SketchConstraintsError::none);
    const Run y = run(kMm, "    point a(0, nope)\n");
    CAD_CHECK(fails(y, E::points, 4, "nope") && y.r.points_error == m::SketchPointsError::eval &&
              y.r.eval.error == m::EvalError::unknown_name);
    const Run z = run(kMm, "    point a(0, 0)\n    line a b\n");
    CAD_CHECK(fails(z, E::points, 5, "b") && z.r.points_error == m::SketchPointsError::unknown_point);
  }
  {  // From the constraints.
    const Run x = run(kMm, "    point a(0, 0)\n    point b(1, 0)\n    parallel a b\n");
    CAD_CHECK(fails(x, E::constraints, 6) && x.r.constraints_error == m::SketchConstraintsError::unknown_statement &&
              x.r.points_error == m::SketchPointsError::none);
    const Run y = run(kMm, "    point a(0, 0)\n    point b(1, 0)\n    distance a b 1 / 0\n");
    CAD_CHECK(fails(y, E::constraints, 6, "1 / 0") && y.r.constraints_error == m::SketchConstraintsError::eval &&
              y.r.eval.error == m::EvalError::division_by_zero);
    const Run z = run(kMm, "    point a(0, 0)\n    point b(1, 0)\n    line a b\n    horizontal e2\n");
    CAD_CHECK(fails(z, E::constraints, 7, "e2") && z.r.constraints_error == m::SketchConstraintsError::unknown_line);
  }
  {  // The points are read before the constraints, wherever the statements are.
    const Run x = run(kMm, "    nonsense\n    point a(0, 0)\n    point a(1, 1)\n");
    CAD_CHECK(fails(x, E::points, 6, "a"));
  }
}

CAD_TEST(not_converged) {
  {  // a is fixed, b is fixed 10 away, and they are asked to be 4 apart: the distance cannot hold.
     // Fixed points are residuals like any other, so all three give way a little; the statement named
     // is one of the three (lines 6 to 8) and its residual is far from 0.
    const Run x = run(kMm, "    point a(0, 0)\n    point b(10, 0)\n    fix a\n    fix b\n    distance a b 4\n");
    CAD_REQUIRE(x.parsed && x.r.error == E::not_converged);
    const std::uint32_t line = x.tree.statements[x.r.stmt].line;
    CAD_CHECK(line >= 6u && line <= 8u && x.r.worst > 1.0 && x.r.iterations == 50u);
    CAD_CHECK(x.r.points.empty() && x.r.lines.empty() && x.r.free.empty() && x.r.expr == 0u);
  }
  {  // The worst constraint is named. a is fixed at v = 0 twice, b at v = 6 twice, and they are asked
     // to be level once: least squares puts a at 1.5 and b at 4.5, so the two fixes are off by 1.5
     // each and `horizontal a b` by 3. It is the third constraint but, with a point statement in
     // between, the sixth statement of the block (line 9).
    const Run x = run(kMm,
                      "    point a(0, 0)\n    point b(10, 6)\n    fix a\n    point c(5, 5)\n    fix b\n"
                      "    horizontal a b\n    fix a\n    fix b\n",
                      1e-9, 40);
    CAD_REQUIRE(x.parsed && x.r.error == E::not_converged);
    CAD_CHECK(x.tree.statements[x.r.stmt].line == 9u && x.r.iterations == 40u && near(x.r.worst, 3.0, 1e-6));
  }
  {  // The iteration limit is the caller's: the rectangle needs more than one step.
    const Run x = run(kMm, std::string(kRect) + "    vertical e4\n", 1e-9, 1);
    CAD_CHECK(x.parsed && x.r.error == E::not_converged && x.r.iterations == 1u && x.r.points.empty());
    // A loose tolerance is met at once: nothing moves.
    const Run y = run(kMm, std::string(kRect) + "    vertical e4\n", 5.0, 0);
    CAD_REQUIRE(y.parsed && y.r.error == E::none && y.r.points.size() == 4u);
    CAD_CHECK(y.r.points[1].mm[0] == 38.0 && y.r.points[1].mm[1] == 1.0 && y.r.iterations == 0u && y.r.worst == 3.0);
  }
}

CAD_TEST(bad_input) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::string body = std::string(kRect) + "    vertical e4\n";
  // The solve tolerance must be finite and > 0; the pivot tolerance finite and >= 0. The statement is
  // the sketch op itself (line 3).
  for (const double tol : {0.0, -1.0, inf, nan}) CAD_CHECK(fails(run(kMm, body, tol), E::bad_input, 3));
  for (const double piv : {-1e-9, inf, nan}) CAD_CHECK(fails(run(kMm, body, 1e-9, 50, piv), E::bad_input, 3));
  CAD_CHECK(run(kMm, body, 1e-9, 50, 0.0).r.error == E::none);
  // A reader's error comes first.
  CAD_CHECK(fails(run(kMm, "    point a(0, 0)\n    fix z\n", nan), E::constraints, 5, "z"));
}
