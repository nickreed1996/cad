// pattern_test.cpp — acceptance tests for T-126: read_grid in cad/model/pattern.hpp.
//
// - the SPEC §0 holes: grid(origin: (10, 10), pitch: (80, 40), count: (2, 2)) gives (10, 10), (90, 10),
//   (10, 50), (90, 50) in that order (SPEC §3.4.1: row-major from the origin, X then Y);
// - argument order free; units, the file unit, parameters, expressions; one-row and one-column grids;
//   the points' exact formula; the instance limit;
// - errors with statement, node and evaluate's result: missing, duplicate, bad statement forms, unknown
//   patterns, bad argument lists, values that are not pairs, evaluation errors, not lengths, origins not
//   finite, pitches not positive, counts that are not whole plain numbers from 1 to the limit, too many
//   instances; the order (origin, pitch, count; first component first); fields reset.
#include "cad/model/pattern.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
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

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

m::GridResult run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_grid(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

// `part p {\n  units mm\n  op hole "h" {\n    pattern <call>\n  }\n}\n`: op 2, pattern 3 on line 4, the
// call at column 13.
std::string src_of(std::string_view call) {
  return "part p {\n  units mm\n  op hole \"h\" {\n    pattern " + std::string(call) + "\n  }\n}\n";
}

// grid(origin: <o>, pitch: <p>, count: <c>), with the columns where the three values start.
struct Grid {
  std::string src;
  std::uint32_t origin_col, pitch_col, count_col;
};
Grid grid(std::string_view o, std::string_view p, std::string_view c) {
  const std::string call =
      "grid(origin: " + std::string(o) + ", pitch: " + std::string(p) + ", count: " + std::string(c) + ")";
  const auto oc = static_cast<std::uint32_t>(13 + 13);
  const auto pc = static_cast<std::uint32_t>(oc + o.size() + 9);
  const auto cc = static_cast<std::uint32_t>(pc + p.size() + 9);
  return Grid{src_of(call), oc, pc, cc};
}

bool all_zero(const m::GridResult& r) {
  return same(r.origin[0], 0.0) && same(r.origin[1], 0.0) && same(r.pitch[0], 0.0) && same(r.pitch[1], 0.0) &&
         r.count[0] == 0u && r.count[1] == 0u && r.points.empty();
}

bool fails(std::string_view src, l::StmtId op, PatternError e, l::StmtId stmt, std::uint32_t line = 0,
           std::uint32_t col = 0, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::GridResult r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee || !all_zero(r)) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

bool point_is(const std::array<double, 2>& p, double u, double v) { return same(p[0], u) && same(p[1], v); }

}  // namespace

CAD_TEST(bracket_holes) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"                                                  // 0
      "  units mm\n"                                                          // 1
      "  op hole \"mount[1..4]\" {\n"                                         // 2
      "    setup top\n"                                                       // 3
      "    type tapped \"M5x0.8\"\n"                                          // 4
      "    depth 10\n"                                                        // 5
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"  // 6
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::GridResult r = run(t, 2);
  CAD_REQUIRE(r.error == PatternError::none);
  CAD_CHECK(r.stmt == 6u && r.expr == 0u && r.eval.error == EvalError::none);
  CAD_CHECK(same(r.origin[0], 10.0) && same(r.origin[1], 10.0) && same(r.pitch[0], 80.0) && same(r.pitch[1], 40.0));
  CAD_CHECK(r.count[0] == 2u && r.count[1] == 2u);
  CAD_REQUIRE(r.points.size() == 4u);
  // mount[1] .. mount[4].
  CAD_CHECK(point_is(r.points[0], 10.0, 10.0) && point_is(r.points[1], 90.0, 10.0));
  CAD_CHECK(point_is(r.points[2], 10.0, 50.0) && point_is(r.points[3], 90.0, 50.0));
}

CAD_TEST(values) {
  // Argument order is free; a 3 x 2 grid in row-major order.
  {
    const l::SyntaxTree t = parse(src_of("grid(count: (3, 2), pitch: (0.1, 2.5), origin: (-1, 0.3))"));
    CAD_REQUIRE(!t.statements.empty());
    const m::GridResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 6u && r.stmt == 3u);
    CAD_CHECK(r.count[0] == 3u && r.count[1] == 2u);
    for (std::uint32_t j = 0; j < 2; ++j) {
      for (std::uint32_t i = 0; i < 3; ++i) {
        // The exact formula: origin + i * pitch, one multiplication and one addition per coordinate.
        const double u = -1.0 + static_cast<double>(i) * 0.1;
        const double v = 0.3 + static_cast<double>(j) * 2.5;
        CAD_CHECK(point_is(r.points[j * 3 + i], u, v));
      }
    }
  }
  // Units, the file unit, parameters, expressions; counts from expressions.
  {
    const l::SyntaxTree t = parse(
        "part p {\n  units in\n  param n = 2\n  param e = 5mm\n"
        "  op hole \"h\" { pattern grid(origin: (1, e), pitch: (2mm, e * 2), count: (n + 1, n / 2)) }\n}\n");
    CAD_REQUIRE(!t.statements.empty());
    const m::GridResult r = run(t, 4);
    CAD_REQUIRE(r.error == PatternError::none && r.stmt == 5u);
    CAD_CHECK(same(r.origin[0], 25.4) && same(r.origin[1], 5.0) && same(r.pitch[0], 2.0) && same(r.pitch[1], 10.0));
    CAD_CHECK(r.count[0] == 3u && r.count[1] == 1u && r.points.size() == 3u);
    CAD_CHECK(point_is(r.points[2], 25.4 + 2.0 * 2.0, 5.0));
  }
  // One instance; one column; the limit exactly.
  {
    const l::SyntaxTree t = parse(src_of("grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))"));
    const m::GridResult r = run(t, 2);
    CAD_CHECK(r.error == PatternError::none && r.points.size() == 1u && point_is(r.points[0], 0.0, 0.0));
  }
  {
    const l::SyntaxTree t = parse(src_of("grid(origin: (5, 7), pitch: (1, 3), count: (1, 4))"));
    const m::GridResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 4u);
    CAD_CHECK(point_is(r.points[3], 5.0, 16.0));
  }
  {
    const l::SyntaxTree t = parse(src_of("grid(origin: (0, 0), pitch: (1, 1), count: (100, 100))"));
    const m::GridResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 10000u);
    CAD_CHECK(m::kMaxPatternInstances == 10000u && point_is(r.points[9999], 99.0, 99.0) &&
              point_is(r.points[100], 0.0, 1.0));
  }
}

CAD_TEST(statement_errors) {
  CAD_CHECK(fails("part p { op hole \"h\" { depth 8 } }", 1, PatternError::missing, 1));
  CAD_CHECK(fails("part p { op hole \"h\" { x { pattern grid(origin: (0, 0), pitch: (1, 1), count: (1, 1)) } } }", 1,
                  PatternError::missing, 1));
  CAD_CHECK(fails("part p { op hole \"h\" { pattern a; depth 1; pattern b } }", 1, PatternError::duplicate, 4));
  for (const char* call : {"", "grid", "= grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))",
                           "grid(origin: (0, 0), pitch: (1, 1), count: (1, 1)) { }",
                           "grid(origin: (0, 0), pitch: (1, 1), count: (1, 1)) extra", "(1, 2)", "\"grid\"",
                           "a.grid(origin: (0, 0))", "grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))(2)",
                           "grid(origin: (0, 0), pitch: (1, 1), count: (1, 1)) = 1"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::bad_form, 3));
  }
  for (const char* call : {"circular(count: 6)", "Grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))",
                           "points((0, 0), (1, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::unknown_pattern, 3, 4, 13));
  }
  for (const char* call : {"grid()", "grid(origin: (0, 0), pitch: (1, 1))", "grid(pitch: (1, 1), count: (1, 1))",
                           "grid(origin: (0, 0), count: (1, 1))", "grid((0, 0), (1, 1), (1, 1))",
                           "grid(origin: (0, 0), pitch: (1, 1), count: (1, 1), skip: (1, 1))",
                           "grid(origin: (0, 0), origin: (0, 0), pitch: (1, 1), count: (1, 1))",
                           "grid(origin: (0, 0), pitch: (1, 1), count: (1, 1), count: (1, 1))",
                           "grid(origin: (0, 0), pitch: (1, 1), (1, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::bad_args, 3, 4, 13));
  }
}

CAD_TEST(value_errors) {
  // Not pairs, in the order origin, pitch, count.
  {
    const Grid g = grid("10", "(80, 40)", "(2, 2)");
    CAD_CHECK(fails(g.src, 2, PatternError::not_pair, 3, 4, g.origin_col));
  }
  {
    const Grid g = grid("(10, 10)", "(80, 40, 1)", "2");
    CAD_CHECK(fails(g.src, 2, PatternError::not_pair, 3, 4, g.pitch_col));
  }
  {
    const Grid g = grid("(10, 10)", "(80, 40)", "f(2)");
    CAD_CHECK(fails(g.src, 2, PatternError::not_pair, 3, 4, g.count_col));
  }
  // Evaluation errors at the component (even when evaluate stops below it).
  {
    const Grid g = grid("(10, 2 * w)", "(80, 40)", "(2, 2)");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.origin_col + 5, EvalError::unknown_name));
  }
  {
    const Grid g = grid("(10, 10)", "(1 / 0, 40)", "(2, 2)");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.pitch_col + 1, EvalError::division_by_zero));
  }
  {
    const Grid g = grid("(10, 10)", "(80, 40)", "(2, n)");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.count_col + 4, EvalError::unknown_name));
  }
  // Lengths: not a length; origin not finite; pitch not positive.
  {
    const Grid g = grid("(10deg, 10)", "(80, 40)", "(2, 2)");
    CAD_CHECK(fails(g.src, 2, PatternError::not_length, 3, 4, g.origin_col + 1));
  }
  {
    const Grid g = grid("(10, 10)", "(80, 4mm * 1mm)", "(2, 2)");
    CAD_CHECK(fails(g.src, 2, PatternError::not_length, 3, 4, g.pitch_col + 5));
  }
  for (const char* p : {"(0, 40)", "(-80, 40)", "(80, -0)", "(80, 1mm - 2mm)"}) {
    const Grid g = grid("(10, 10)", p, "(2, 2)");
    const std::uint32_t col = std::string_view(p).substr(0, 3) == "(80" ? g.pitch_col + 5 : g.pitch_col + 1;
    CAD_CHECK(fails(g.src, 2, PatternError::not_positive, 3, 4, col));
  }
  {
    const Grid g = grid("(-10, -20)", "(80, 40)", "(2, 2)");
    const l::SyntaxTree t = parse(g.src);
    const m::GridResult r = run(t, 2);
    CAD_CHECK(r.error == PatternError::none && point_is(r.points[3], 70.0, 20.0));
  }
  CAD_CHECK(fails("part p {\n  units ft\n  op hole \"h\" {\n    pattern grid(origin: (1e307, 0), pitch: (1, 1), "
                  "count: (1, 1))\n  }\n}\n",
                  2, PatternError::not_finite, 3, 4, 27));
  CAD_CHECK(fails("part p {\n  units ft\n  op hole \"h\" {\n    pattern grid(origin: (0, 0), pitch: (1e307, 1), "
                  "count: (1, 1))\n  }\n}\n",
                  2, PatternError::not_positive, 3, 4, 42));
  // Counts: whole plain numbers from 1 to the limit.
  for (const char* c : {"(0, 2)", "(-1, 2)", "(2.5, 2)", "(2mm, 2)", "(2deg, 2)", "(10001, 1)", "(1e300, 1)",
                        "(-0, 1)", "(0.999, 1)"}) {
    const Grid g = grid("(10, 10)", "(80, 40)", c);
    CAD_CHECK(fails(g.src, 2, PatternError::not_count, 3, 4, g.count_col + 1));
  }
  {
    const Grid g = grid("(10, 10)", "(80, 40)", "(2, 1.5)");
    CAD_CHECK(fails(g.src, 2, PatternError::not_count, 3, 4, g.count_col + 4));
  }
  // Too many instances in all (expr = the count pair).
  for (const char* c : {"(101, 100)", "(10000, 2)", "(5000, 5000)"}) {
    const Grid g = grid("(10, 10)", "(80, 40)", c);
    CAD_CHECK(fails(g.src, 2, PatternError::too_many, 3, 4, g.count_col));
  }
  // Order: a bad origin wins over a bad pitch and a bad count.
  {
    const Grid g = grid("(x, 10)", "(-1, 40)", "(0, 0)");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.origin_col + 1, EvalError::unknown_name));
  }
  {
    const Grid g = grid("(10, 10)", "(-1, 40)", "(0, 0)");
    CAD_CHECK(fails(g.src, 2, PatternError::not_positive, 3, 4, g.pitch_col + 1));
  }
}
