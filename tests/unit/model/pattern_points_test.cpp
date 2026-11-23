// pattern_points_test.cpp — acceptance tests for T-228: read_points in
// cad/model/pattern_points.hpp, the pattern `points((u, v), (u, v), ...)` — SPEC §4.4's explicit
// list of points.
//
// - one point and longer lists come back in the order written (instance k is point k), in mm:
//   units, the file unit, parameters, expressions; negative and zero coordinates; a repeated point
//   is read as written;
// - errors with statement, node and evaluate's result: missing, duplicate, bad statement forms, the
//   other patterns (unknown_pattern), named arguments and no points (bad_args), a point that is not a pair, evaluation errors, not lengths,
//   not finite; the argument list is checked before any point, the points in order, the first
//   coordinate first; no points on failure.
#include "cad/model/pattern_points.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::EvalError;
using m::PatternError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

m::PointsResult run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_points(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

// `part p {\n  units mm\n  op hole "h" {\n    pattern <call>\n  }\n}\n`: op 2, pattern 3 on line 4,
// the call at column 13, so `points(`'s first argument starts at column 20.
std::string src_of(std::string_view call) {
  return "part p {\n  units mm\n  op hole \"h\" {\n    pattern " + std::string(call) + "\n  }\n}\n";
}

bool fails(std::string_view src, l::StmtId op, PatternError e, l::StmtId stmt, std::uint32_t line = 0,
           std::uint32_t col = 0, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::PointsResult r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee || !r.points.empty()) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

bool point_is(const std::array<double, 2>& p, double u, double v) { return near(p[0], u) && near(p[1], v); }

}  // namespace

CAD_TEST(three_points) {
  const l::SyntaxTree t = parse(
      "part \"plate\" {\n"                                  // 0
      "  units mm\n"                                        // 1
      "  op hole \"pin[1..3]\" {\n"                        // 2
      "    setup top\n"                                     // 3
      "    pattern points((30, 20), (70, 20), (50, 45))\n" // 4
      "    depth 8\n"                                       // 5
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::PointsResult r = run(t, 2);
  CAD_REQUIRE(r.error == PatternError::none);
  CAD_CHECK(r.stmt == 4u && r.expr == 0u && r.eval.error == EvalError::none);
  CAD_REQUIRE(r.points.size() == 3u);
  CAD_CHECK(point_is(r.points[0], 30.0, 20.0) && point_is(r.points[1], 70.0, 20.0) && point_is(r.points[2], 50.0, 45.0));
}

CAD_TEST(values) {
  // The order written is the order returned, clockwise or not; negative and zero coordinates.
  {
    const l::SyntaxTree t = parse(src_of("points((0, 0), (-5, 10), (10, 10), (10, -2.5), (4, 0))"));
    CAD_REQUIRE(!t.statements.empty());
    const m::PointsResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 5u && r.stmt == 3u);
    CAD_CHECK(point_is(r.points[0], 0.0, 0.0) && point_is(r.points[1], -5.0, 10.0) && point_is(r.points[2], 10.0, 10.0) &&
              point_is(r.points[3], 10.0, -2.5) && point_is(r.points[4], 4.0, 0.0));
  }
  // Units, the file unit, parameters, expressions.
  {
    const l::SyntaxTree t = parse(
        "part p {\n  units in\n  param w = 2\n  param e = 5mm\n"
        "  op hole \"h\" { pattern points((1, e), (w, e * 2), (1cm + e, -e), (0mm, 0)) }\n}\n");
    CAD_REQUIRE(!t.statements.empty());
    const m::PointsResult r = run(t, 4);
    CAD_REQUIRE(r.error == PatternError::none && r.stmt == 5u && r.points.size() == 4u);
    CAD_CHECK(point_is(r.points[0], 25.4, 5.0) && point_is(r.points[1], 50.8, 10.0) &&
              point_is(r.points[2], 15.0, -5.0) && point_is(r.points[3], 0.0, 0.0));
  }
  // The reader reads; two holes in one place are the op's to refuse.
  {
    const l::SyntaxTree t = parse(src_of("points((1, 1), (1, 1), (2, 2))"));
    const m::PointsResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 3u);
    CAD_CHECK(point_is(r.points[1], 1.0, 1.0) && point_is(r.points[2], 2.0, 2.0));
  }
  // One point is a pattern of one; two are two.
  {
    const l::SyntaxTree t = parse(src_of("points((7, -3))"));
    const m::PointsResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 1u && r.stmt == 3u && r.expr == 0u);
    CAD_CHECK(point_is(r.points[0], 7.0, -3.0));
    const l::SyntaxTree t2 = parse(src_of("points((7, -3), (8mm, 1cm))"));
    const m::PointsResult r2 = run(t2, 2);
    CAD_REQUIRE(r2.error == PatternError::none && r2.points.size() == 2u);
    CAD_CHECK(point_is(r2.points[1], 8.0, 10.0));
  }
  // Many points.
  {
    std::string call = "points(";
    for (int i = 0; i < 200; ++i) call += (i ? ", (" : "(") + std::to_string(i) + ", " + std::to_string(i * i) + ")";
    call += ")";
    const l::SyntaxTree t = parse(src_of(call));
    CAD_REQUIRE(!t.statements.empty());
    const m::PointsResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 200u);
    CAD_CHECK(point_is(r.points[199], 199.0, 39601.0) && point_is(r.points[7], 7.0, 49.0));
  }
}

CAD_TEST(statement_errors) {
  const char* ok = "points((0, 0), (1, 0), (0, 1))";
  CAD_CHECK(fails("part p { op hole \"h\" { depth 8 } }", 1, PatternError::missing, 1));
  CAD_CHECK(fails(std::string("part p { op hole \"h\" { x { pattern ") + ok + " } } }", 1, PatternError::missing, 1));
  CAD_CHECK(fails("part p { op hole \"h\" { pattern a; depth 1; pattern b } }", 1, PatternError::duplicate, 4));
  for (const char* call : {"", "points", "= points((0, 0), (1, 0), (0, 1))", "points((0, 0), (1, 0), (0, 1)) { }",
                           "points((0, 0), (1, 0), (0, 1)) extra", "(1, 2)", "\"points\"", "a.points((0, 0))",
                           "points((0, 0), (1, 0), (0, 1))(2)"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::bad_form, 3));
  }
  for (const char* call : {"grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))", "circular(center: (0, 0), radius: 1, count: 1)",
                           "polygon((0, 0), (1, 0), (0, 1))", "Points((0, 0), (1, 0), (0, 1))",
                           "point((0, 0))", "pointss((0, 0))"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::unknown_pattern, 3, 4, 13));
  }
  // Points are positional and there is at least one.
  for (const char* call : {"points()", "points(points: (0, 0), (1, 0), (0, 1))", "points((0, 0), (1, 0), p: (0, 1))",
                           "points(at: (0, 0))", "points(a: (0, 0), b: (1, 0), c: (0, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::bad_args, 3, 4, 13));
  }
  // The argument list is checked before any point: a named argument after a bad point.
  CAD_CHECK(fails(src_of("points(5, (1, 0), p: (0, 1))"), 2, PatternError::bad_args, 3, 4, 13));
  const l::SyntaxTree t = parse(src_of(ok));
  CAD_CHECK(!t.statements.empty() && run(t, 2).error == PatternError::none);
}

CAD_TEST(point_errors) {
  // `points(` starts at column 13, so the first point is at 20; "(0, 0), " is 8 wide.
  CAD_CHECK(fails(src_of("points(5, (1, 0), (0, 1))"), 2, PatternError::not_pair, 3, 4, 20));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 0, 2), (0, 1))"), 2, PatternError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 0), f(0, 1))"), 2, PatternError::not_pair, 3, 4, 36));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 0), (0, 1), \"p\")"), 2, PatternError::not_pair, 3, 4, 44));
  // Two children do not make a pair: a sum, a call with one argument, an index.
  CAD_CHECK(fails(src_of("points((0, 0), 1 + 2, (0, 1))"), 2, PatternError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(src_of("points((0, 0), f(1), (0, 1))"), 2, PatternError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(src_of("points((0, 0), a[1], (0, 1))"), 2, PatternError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(src_of("points((0, 0), (1, nope), (0, 1))"), 2, PatternError::eval, 3, 4, 32, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 0), (nope, 1))"), 2, PatternError::eval, 3, 4, 37, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 0), (0, 1e308 * 10))"), 2, PatternError::eval, 3, 4, 40, EvalError::not_finite));
  CAD_CHECK(fails(src_of("points((30deg, 0), (1, 0), (0, 1))"), 2, PatternError::not_length, 3, 4, 21));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 1mm * 1mm), (0, 1))"), 2, PatternError::not_length, 3, 4, 32));
  CAD_CHECK(fails(src_of("points((0, 0), (1, 0), (0, 1 / 1mm))"), 2, PatternError::not_length, 3, 4, 40));
  // evaluate never returns a value that is not finite, so only the file's unit factor can make one.
  CAD_CHECK(fails("part p {\n  units ft\n  op hole \"h\" {\n    pattern points((0, 0), (1, 0), (0, 1e307))\n  }\n}\n", 2,
                  PatternError::not_finite, 3, 4, 40));
  CAD_CHECK(fails("part p {\n  units ft\n  op hole \"h\" {\n    pattern points((1e307, 0), (1, 0), (0, 1))\n  }\n}\n", 2,
                  PatternError::not_finite, 3, 4, 21));
  // The first bad point wins, and in a point the first coordinate.
  CAD_CHECK(fails(src_of("points((0, 0), (1deg, nope), 5)"), 2, PatternError::not_length, 3, 4, 29));
  CAD_CHECK(fails(src_of("points((0, 0), (nope, 1deg), 5)"), 2, PatternError::eval, 3, 4, 29, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("points(5, (1deg, nope), (0, 1))"), 2, PatternError::not_pair, 3, 4, 20));
  CAD_CHECK(fails(src_of("points(5, nope)"), 2, PatternError::not_pair, 3, 4, 20));
  CAD_CHECK(fails(src_of("points((1, 2), nope)"), 2, PatternError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(src_of("points(nope)"), 2, PatternError::not_pair, 3, 4, 20));
}
