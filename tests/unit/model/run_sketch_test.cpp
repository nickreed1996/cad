// run_sketch_test.cpp — acceptance tests for T-375: the runner of `op sketch`
// (cad/model/run_sketch.hpp: the three constants, SketchError, solve_op_sketch, sketch_error_value,
// run_sketch; D-050, D-052).
//
// - a sketch that solves runs clean and changes nothing in the part;
// - solve_op_sketch is solve_sketch with the build's numbers: tolerance ctx.tol * kSketchTolFactor,
//   kSketchMaxIterations steps, pivot tolerance kSketchPivotTol;
// - every refusal becomes RunError::op with the SketchError value, the statement and the expression;
// - a patterned sketch is refused.
#include "cad/model/run_sketch.hpp"
#include "cad_test.hpp"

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
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/sketch_solved.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SketchError;

namespace {

struct Ran {
  l::SyntaxTree tree;
  m::RunResult run;
  m::SolvedSketch solved;   // solve_op_sketch on the same op
  m::PartState state;       // after run_sketch
  bool parsed = false;
};

// A part with `units mm` and one `op sketch "<name>"` whose block is `body` (op on line 3, block from
// line 4), run with body tolerance `tol`.
Ran ran(std::string_view body, double tol = 1e-6, std::string_view name = "s", std::string_view units = "mm") {
  Ran out;
  std::vector<l::Diagnostic> d;
  const std::string src =
      "part \"p\" {\n  units " + std::string(units) + "\n  op sketch \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n}\n";
  if (!l::parse_file(l::tokenize(src), out.tree, d) || out.tree.statements.empty()) return out;
  const m::OpsResult ops = m::collect_ops(out.tree, out.tree.root);
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  if (ops.error != m::OpsError::none || ops.ops.size() != 1u || p.error != m::ParamError::none ||
      u.error != m::UnitsError::none)
    return out;
  m::OpContext ctx;
  ctx.tree = &out.tree;
  ctx.params = std::span<const m::Param>(p.params.data(), p.params.size());
  ctx.file_factor = u.factor;
  ctx.tol = tol;
  out.state.names = {"kept"};
  out.run = m::run_sketch(out.state, ctx, ops.ops[0]);
  out.solved = m::solve_op_sketch(ctx, ops.ops[0].stmt);
  out.parsed = true;
  return out;
}

bool clean(const Ran& x) {
  return x.parsed && x.run.error == m::RunError::none && x.run.op_error == 0u && x.run.stmt == 0u && x.run.expr == 0u &&
         x.state.names == std::vector<std::string>({"kept"}) && x.state.body.faces.empty();
}

// RunError::op with SketchError e at the statement on `line`; `expr` is the text of the expression
// named ("" for expr 0). The part is untouched.
bool fails(const Ran& x, E e, std::uint32_t line, std::string_view expr = "") {
  if (!x.parsed || x.run.error != m::RunError::op || x.run.op_error != static_cast<std::uint8_t>(e)) return false;
  if (x.tree.statements[x.run.stmt].line != line) return false;
  if (x.state.names != std::vector<std::string>({"kept"}) || !x.state.body.faces.empty()) return false;
  if (expr.empty()) return x.run.expr == 0u;
  return x.run.expr != 0u && l::format_expr(x.tree.exprs, x.run.expr) == expr;
}

bool near(double a, double b, double tol = 1e-7) { return std::fabs(a - b) <= tol; }

const char* const kRect =
    "    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n    point d(3, 30)\n"
    "    line a b\n    line b c\n    line c d\n    line d a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    distance a b 40\n    distance b c 30\n";
const char* const kPts = "    point a(0, 0)\n    point b(10, 0)\n";  // lines 4 and 5

}  // namespace

CAD_TEST(numbers) {
  CAD_CHECK(m::kSketchTolFactor == 1e-3);
  CAD_CHECK(m::kSketchMaxIterations == 100u);
  CAD_CHECK(m::kSketchPivotTol == 1e-6);
  // The values are fixed: the points reader's own 1 to 7, the constraints reader's plus 10, then 20, 21.
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::point_form) == 1 && static_cast<int>(E::reserved_name) == 2);
  CAD_CHECK(static_cast<int>(E::duplicate_point) == 3 && static_cast<int>(E::point_eval) == 4);
  CAD_CHECK(static_cast<int>(E::point_not_length) == 5 && static_cast<int>(E::line_unknown_point) == 6);
  CAD_CHECK(static_cast<int>(E::line_same_point) == 7 && static_cast<int>(E::unknown_statement) == 11);
  CAD_CHECK(static_cast<int>(E::constraint_form) == 12 && static_cast<int>(E::unknown_point) == 13);
  CAD_CHECK(static_cast<int>(E::unknown_line) == 14 && static_cast<int>(E::same_point) == 15);
  CAD_CHECK(static_cast<int>(E::length_eval) == 16 && static_cast<int>(E::not_length) == 17);
  CAD_CHECK(static_cast<int>(E::not_positive) == 18 && static_cast<int>(E::bad_tolerance) == 20);
  CAD_CHECK(static_cast<int>(E::not_converged) == 21);
}

CAD_TEST(a_sketch_that_solves) {
  {
    const Ran x = ran(std::string(kRect) + "    vertical e4\n");
    CAD_CHECK(clean(x));
    // solve_op_sketch gives the solved sketch itself.
    CAD_REQUIRE(x.solved.error == m::SolvedSketchError::none && x.solved.points.size() == 4u);
    CAD_CHECK(near(x.solved.points[1].mm[0], 40.0) && near(x.solved.points[1].mm[1], 0.0));
    CAD_CHECK(near(x.solved.points[2].mm[0], 40.0) && near(x.solved.points[2].mm[1], 30.0));
    CAD_CHECK(x.solved.free.empty() && x.solved.worst <= 1e-9);
  }
  // Under-constrained is not an error of the build (the warning is cad check's).
  {
    const Ran x = ran(kRect);
    CAD_CHECK(clean(x) && x.solved.free == std::vector<std::size_t>({6}));
  }
  {  // The file's unit reaches the readers: one inch is 25.4 mm.
    const Ran x = ran("    point a(0, 0)\n    point b(0.9, 0.1)\n    fix a\n    horizontal a b\n    distance a b 1\n", 1e-6, "s", "in");
    CAD_REQUIRE(clean(x) && x.solved.points.size() == 2u);
    CAD_CHECK(near(x.solved.points[1].mm[0], 25.4) && near(x.solved.points[1].mm[1], 0.0));
  }
  CAD_CHECK(clean(ran("")));
  CAD_CHECK(clean(ran("    point a(1, 2)\n")));
  {  // Drawn far off: more than a handful of steps are allowed.
    const Ran x = ran("    point a(5, -7)\n    point b(20, 15)\n    point c(60, 10)\n    point d(-15, 45)\n"
                      "    line a b\n    line b c\n    line c d\n    line d a\n"
                      "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    distance a b 40\n"
                      "    distance b c 30\n    vertical e4\n");
    CAD_CHECK(clean(x) && x.solved.error == m::SolvedSketchError::none && x.solved.iterations > 4u);
    CAD_REQUIRE(x.solved.points.size() == 4u);
    CAD_CHECK(near(x.solved.points[0].mm[0], 5.0) && near(x.solved.points[0].mm[1], -7.0));
    CAD_CHECK(near(x.solved.points[2].mm[0], 45.0) && near(x.solved.points[2].mm[1], 23.0));
  }
}

CAD_TEST(the_builds_numbers) {
  // a and b are fixed 10 apart and asked to be 10.000003 apart. The best that can be done leaves each
  // of the three about 1e-6 off. The solve tolerance is ctx.tol * 1e-3:
  const std::string body = std::string(kPts) + "    fix a\n    fix b\n    distance a b 10.000003\n";
  // tol 1e-6 -> 1e-9: not met, and kSketchMaxIterations steps are tried.
  const Ran tight = ran(body, 1e-6);
  CAD_CHECK(tight.parsed && tight.run.error == m::RunError::op &&
            tight.run.op_error == static_cast<std::uint8_t>(E::not_converged));
  CAD_CHECK(tight.solved.error == m::SolvedSketchError::not_converged && tight.solved.iterations == 100u);
  CAD_CHECK(tight.solved.worst > 5e-7 && tight.solved.worst < 2e-6);
  // tol 1e-4 -> 1e-7: still not met (it would be with the body tolerance itself).
  CAD_CHECK(ran(body, 1e-4).run.error == m::RunError::op);
  // tol 1e-2 -> 1e-5: met at once, nothing moves.
  const Ran loose = ran(body, 1e-2);
  CAD_CHECK(clean(loose) && loose.solved.error == m::SolvedSketchError::none && loose.solved.iterations == 0u);
  // The pivot tolerance 1e-6: a distance on a segment drawn 1e-4 off vertical ties a.u (derivative
  // about 2.5e-6 would not: see the second sketch).
  CAD_CHECK(ran("    point a(0, 0)\n    point b(0.004, 40)\n    distance a b 40\n").solved.free == std::vector<std::size_t>({1, 2, 3}));
  CAD_CHECK(ran("    point a(0, 0)\n    point b(0.00002, 40)\n    distance a b 40\n").solved.free == std::vector<std::size_t>({0, 2, 3}));
  // It is that number whatever the body tolerance is.
  CAD_CHECK(ran("    point a(0, 0)\n    point b(0.004, 40)\n    distance a b 40\n", 1e-2).solved.free ==
            std::vector<std::size_t>({1, 2, 3}));
}

CAD_TEST(refusals_from_the_points) {
  CAD_CHECK(fails(ran("    point a\n"), E::point_form, 4, "a"));
  CAD_CHECK(fails(ran("    point e1(0, 0)\n"), E::reserved_name, 4, "e1"));
  CAD_CHECK(fails(ran(std::string(kPts) + "    point a(1, 1)\n"), E::duplicate_point, 6, "a"));
  CAD_CHECK(fails(ran("    point a(0, nope)\n"), E::point_eval, 4, "nope"));
  CAD_CHECK(fails(ran("    point a(30deg, 0)\n"), E::point_not_length, 4, "30deg"));
  CAD_CHECK(fails(ran(std::string(kPts) + "    line a z\n"), E::line_unknown_point, 6, "z"));
  CAD_CHECK(fails(ran(std::string(kPts) + "    line b b\n"), E::line_same_point, 6, "b"));
}

CAD_TEST(refusals_from_the_constraints) {
  const std::string p = kPts;
  CAD_CHECK(fails(ran(p + "    parallel a b\n"), E::unknown_statement, 6));
  CAD_CHECK(fails(ran(p + "    fix a b\n"), E::constraint_form, 6));
  CAD_CHECK(fails(ran(p + "    fix 5\n"), E::constraint_form, 6, "5"));
  CAD_CHECK(fails(ran(p + "    fix z\n"), E::unknown_point, 6, "z"));
  CAD_CHECK(fails(ran(p + "    horizontal e1\n"), E::unknown_line, 6, "e1"));
  CAD_CHECK(fails(ran(p + "    coincident a a\n"), E::same_point, 6, "a"));
  CAD_CHECK(fails(ran(p + "    distance a b nope\n"), E::length_eval, 6, "nope"));
  CAD_CHECK(fails(ran(p + "    distance a b 30deg\n"), E::not_length, 6, "30deg"));
  CAD_CHECK(fails(ran(p + "    distance a b 0\n"), E::not_positive, 6, "0"));
}

CAD_TEST(refusals_from_the_solve) {
  // Contradictory: the statement of the worst constraint. a is fixed twice, b twice, and they are asked
  // to be level once (line 8): see the solved-sketch tests for the arithmetic.
  const Ran x = ran("    point a(0, 0)\n    point b(10, 6)\n    fix a\n    fix b\n    horizontal a b\n    fix a\n    fix b\n");
  CAD_CHECK(fails(x, E::not_converged, 8));
  // A body tolerance that is not usable: the sketch op itself (line 3).
  CAD_CHECK(fails(ran(kRect, 0.0), E::bad_tolerance, 3));
  CAD_CHECK(fails(ran(kRect, -1e-6), E::bad_tolerance, 3));
}

CAD_TEST(error_values) {
  // sketch_error_value: the number for each kind of refusal of a SolvedSketch.
  m::SolvedSketch s;
  CAD_CHECK(m::sketch_error_value(s) == 0u);
  s.error = m::SolvedSketchError::points;
  for (std::uint8_t k = 1; k <= 7; ++k) {
    s.points_error = static_cast<m::SketchPointsError>(k);
    s.constraints_error = static_cast<m::SketchConstraintsError>(3);  // not looked at
    CAD_CHECK(m::sketch_error_value(s) == k);
  }
  s.error = m::SolvedSketchError::constraints;
  for (std::uint8_t k = 1; k <= 8; ++k) {
    s.constraints_error = static_cast<m::SketchConstraintsError>(k);
    s.points_error = static_cast<m::SketchPointsError>(5);  // not looked at
    CAD_CHECK(m::sketch_error_value(s) == 10u + k);
  }
  s.error = m::SolvedSketchError::bad_input;
  CAD_CHECK(m::sketch_error_value(s) == 20u);
  s.error = m::SolvedSketchError::not_converged;
  CAD_CHECK(m::sketch_error_value(s) == 21u);
}

CAD_TEST(patterned) {
  // A sketch has no instances: a range in its name is refused at the op statement, before anything is read.
  const Ran x = ran("    point a\n", 1e-6, "s[1..3]");
  CAD_CHECK(x.parsed && x.run.error == m::RunError::count && x.run.op_error == 0u &&
            x.tree.statements[x.run.stmt].line == 3u && x.run.expr == 0u);
}
