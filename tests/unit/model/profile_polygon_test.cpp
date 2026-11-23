// profile_polygon_test.cpp — acceptance tests for T-219: read_polygon in
// cad/model/profile_polygon.hpp, the inline profile `polygon((u, v), (u, v), ...)` of SPEC §4.2.4.
//
// - a triangle and longer lists come back in the order written, in mm: units, the file unit,
//   parameters, expressions; negative and zero coordinates; points the geometry would refuse
//   (repeated, on one line) are read as written;
// - errors with statement, node and evaluate's result: missing, duplicate, bad statement forms, the
//   other shapes (unknown_shape), named arguments and fewer than three points (bad_args), a point
//   that is not a pair, evaluation errors, not lengths, not finite; the argument list is checked
//   before any point, the points in order, the first coordinate first; no points on failure.
#include "cad/model/profile_polygon.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::EvalError;
using m::ProfileError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

m::PolygonResult run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_polygon(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

// `part p {\n  units mm\n  op pocket "h" {\n    profile <call>\n  }\n}\n`: op 2, profile 3 on line 4,
// the call at column 13, so `polygon(`'s first argument starts at column 21.
std::string src_of(std::string_view call) {
  return "part p {\n  units mm\n  op pocket \"h\" {\n    profile " + std::string(call) + "\n  }\n}\n";
}

bool fails(std::string_view src, l::StmtId op, ProfileError e, l::StmtId stmt, std::uint32_t line = 0,
           std::uint32_t col = 0, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::PolygonResult r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee || !r.points.empty()) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

bool point_is(const std::array<double, 2>& p, double u, double v) { return near(p[0], u) && near(p[1], v); }

}  // namespace

CAD_TEST(triangle) {
  const l::SyntaxTree t = parse(
      "part \"plate\" {\n"                                  // 0
      "  units mm\n"                                        // 1
      "  op pocket \"wedge\" {\n"                           // 2
      "    setup top\n"                                     // 3
      "    profile polygon((30, 20), (70, 20), (50, 45))\n" // 4
      "    depth 8\n"                                       // 5
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::PolygonResult r = run(t, 2);
  CAD_REQUIRE(r.error == ProfileError::none);
  CAD_CHECK(r.stmt == 4u && r.expr == 0u && r.eval.error == EvalError::none);
  CAD_REQUIRE(r.points.size() == 3u);
  CAD_CHECK(point_is(r.points[0], 30.0, 20.0) && point_is(r.points[1], 70.0, 20.0) && point_is(r.points[2], 50.0, 45.0));
}

CAD_TEST(values) {
  // The order written is the order returned, clockwise or not; negative and zero coordinates.
  {
    const l::SyntaxTree t = parse(src_of("polygon((0, 0), (-5, 10), (10, 10), (10, -2.5), (4, 0))"));
    CAD_REQUIRE(!t.statements.empty());
    const m::PolygonResult r = run(t, 2);
    CAD_REQUIRE(r.error == ProfileError::none && r.points.size() == 5u && r.stmt == 3u);
    CAD_CHECK(point_is(r.points[0], 0.0, 0.0) && point_is(r.points[1], -5.0, 10.0) && point_is(r.points[2], 10.0, 10.0) &&
              point_is(r.points[3], 10.0, -2.5) && point_is(r.points[4], 4.0, 0.0));
  }
  // Units, the file unit, parameters, expressions.
  {
    const l::SyntaxTree t = parse(
        "part p {\n  units in\n  param w = 2\n  param e = 5mm\n"
        "  op pocket \"h\" { profile polygon((1, e), (w, e * 2), (1cm + e, -e), (0mm, 0)) }\n}\n");
    CAD_REQUIRE(!t.statements.empty());
    const m::PolygonResult r = run(t, 4);
    CAD_REQUIRE(r.error == ProfileError::none && r.stmt == 5u && r.points.size() == 4u);
    CAD_CHECK(point_is(r.points[0], 25.4, 5.0) && point_is(r.points[1], 50.8, 10.0) &&
              point_is(r.points[2], 15.0, -5.0) && point_is(r.points[3], 0.0, 0.0));
  }
  // The reader reads; the geometry is polygon_ring's to refuse: a repeated point, three on a line.
  {
    const l::SyntaxTree t = parse(src_of("polygon((1, 1), (1, 1), (2, 2))"));
    const m::PolygonResult r = run(t, 2);
    CAD_REQUIRE(r.error == ProfileError::none && r.points.size() == 3u);
    CAD_CHECK(point_is(r.points[1], 1.0, 1.0) && point_is(r.points[2], 2.0, 2.0));
  }
  // Many points.
  {
    std::string call = "polygon(";
    for (int i = 0; i < 200; ++i) call += (i ? ", (" : "(") + std::to_string(i) + ", " + std::to_string(i * i) + ")";
    call += ")";
    const l::SyntaxTree t = parse(src_of(call));
    CAD_REQUIRE(!t.statements.empty());
    const m::PolygonResult r = run(t, 2);
    CAD_REQUIRE(r.error == ProfileError::none && r.points.size() == 200u);
    CAD_CHECK(point_is(r.points[199], 199.0, 39601.0) && point_is(r.points[7], 7.0, 49.0));
  }
}

CAD_TEST(statement_errors) {
  const char* ok = "polygon((0, 0), (1, 0), (0, 1))";
  CAD_CHECK(fails("part p { op pocket \"h\" { depth 8 } }", 1, ProfileError::missing, 1));
  CAD_CHECK(fails(std::string("part p { op pocket \"h\" { x { profile ") + ok + " } } }", 1, ProfileError::missing, 1));
  CAD_CHECK(fails("part p { op pocket \"h\" { profile a; depth 1; profile b } }", 1, ProfileError::duplicate, 4));
  for (const char* call : {"", "polygon", "= polygon((0, 0), (1, 0), (0, 1))", "polygon((0, 0), (1, 0), (0, 1)) { }",
                           "polygon((0, 0), (1, 0), (0, 1)) extra", "(1, 2)", "\"polygon\"", "a.polygon((0, 0))",
                           "polygon((0, 0), (1, 0), (0, 1))(2)"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::bad_form, 3));
  }
  for (const char* call : {"rect(center: (0, 0), size: (1, 1))", "circle(center: (0, 0), diameter: 1)",
                           "slot(center: (0, 0), size: (2, 1))", "Polygon((0, 0), (1, 0), (0, 1))",
                           "poly((0, 0), (1, 0), (0, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::unknown_shape, 3, 4, 13));
  }
  // Points are positional and there are at least three.
  for (const char* call : {"polygon()", "polygon((0, 0))", "polygon((0, 0), (1, 0))",
                           "polygon(points: (0, 0), (1, 0), (0, 1))", "polygon((0, 0), (1, 0), p: (0, 1))",
                           "polygon((0, 0), (1, 0), (0, 1), (1, 1), close: (0, 0))",
                           "polygon(a: (0, 0), b: (1, 0), c: (0, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::bad_args, 3, 4, 13));
  }
  // The argument list is checked before any point: a named argument after a bad point, and two
  // arguments of which the first is bad.
  CAD_CHECK(fails(src_of("polygon(5, (1, 0), p: (0, 1))"), 2, ProfileError::bad_args, 3, 4, 13));
  CAD_CHECK(fails(src_of("polygon(5, nope)"), 2, ProfileError::bad_args, 3, 4, 13));
  const l::SyntaxTree t = parse(src_of(ok));
  CAD_CHECK(!t.statements.empty() && run(t, 2).error == ProfileError::none);
}

CAD_TEST(point_errors) {
  // `polygon(` starts at column 13, so the first point is at 21; "(0, 0), " is 8 wide.
  CAD_CHECK(fails(src_of("polygon(5, (1, 0), (0, 1))"), 2, ProfileError::not_pair, 3, 4, 21));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 0, 2), (0, 1))"), 2, ProfileError::not_pair, 3, 4, 29));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 0), f(0, 1))"), 2, ProfileError::not_pair, 3, 4, 37));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 0), (0, 1), \"p\")"), 2, ProfileError::not_pair, 3, 4, 45));
  // Two children do not make a pair: a sum, a call with one argument, an index.
  CAD_CHECK(fails(src_of("polygon((0, 0), 1 + 2, (0, 1))"), 2, ProfileError::not_pair, 3, 4, 29));
  CAD_CHECK(fails(src_of("polygon((0, 0), f(1), (0, 1))"), 2, ProfileError::not_pair, 3, 4, 29));
  CAD_CHECK(fails(src_of("polygon((0, 0), a[1], (0, 1))"), 2, ProfileError::not_pair, 3, 4, 29));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, nope), (0, 1))"), 2, ProfileError::eval, 3, 4, 33, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 0), (nope, 1))"), 2, ProfileError::eval, 3, 4, 38, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 0), (0, 1e308 * 10))"), 2, ProfileError::eval, 3, 4, 41, EvalError::not_finite));
  CAD_CHECK(fails(src_of("polygon((30deg, 0), (1, 0), (0, 1))"), 2, ProfileError::not_length, 3, 4, 22));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 1mm * 1mm), (0, 1))"), 2, ProfileError::not_length, 3, 4, 33));
  CAD_CHECK(fails(src_of("polygon((0, 0), (1, 0), (0, 1 / 1mm))"), 2, ProfileError::not_length, 3, 4, 41));
  // evaluate never returns a value that is not finite, so only the file's unit factor can make one.
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"h\" {\n    profile polygon((0, 0), (1, 0), (0, 1e307))\n  }\n}\n", 2,
                  ProfileError::not_finite, 3, 4, 41));
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"h\" {\n    profile polygon((1e307, 0), (1, 0), (0, 1))\n  }\n}\n", 2,
                  ProfileError::not_finite, 3, 4, 22));
  // The first bad point wins, and in a point the first coordinate.
  CAD_CHECK(fails(src_of("polygon((0, 0), (1deg, nope), 5)"), 2, ProfileError::not_length, 3, 4, 30));
  CAD_CHECK(fails(src_of("polygon((0, 0), (nope, 1deg), 5)"), 2, ProfileError::eval, 3, 4, 30, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("polygon(5, (1deg, nope), (0, 1))"), 2, ProfileError::not_pair, 3, 4, 21));
}
