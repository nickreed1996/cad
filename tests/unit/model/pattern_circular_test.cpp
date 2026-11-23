// pattern_circular_test.cpp — acceptance tests for T-216: read_circular in
// cad/model/pattern_circular.hpp, and PatternError::not_angle with its name.
//
// - circular(center: (50, 30), radius: 20, count: 4) gives (70, 30), (50, 50), (30, 30), (50, 10) in
//   that order (SPEC §3.4.1: counter-clockwise from the start angle), each within 1e-12 — the points
//   come from std::cos and std::sin, which are not the same bits in every C library (D-004);
// - `start:` is optional (0 when absent), an angle with a unit or a plain number of radians; argument
//   order free; units, the file unit, parameters, expressions; one instance; the limit;
// - errors with statement, node and evaluate's result: missing, duplicate, bad statement forms, unknown
//   patterns (grid among them), bad argument lists, a centre that is not a pair, evaluation errors,
//   not lengths, a centre not finite, a radius not positive, a count that is not a whole plain number
//   from 1 to the limit, a start that is not an angle; the order (center, radius, count,
//   start); fields reset;
// - error_name spells every PatternError, not_angle last.
#include "cad/model/pattern_circular.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::EvalError;
using m::PatternError;

namespace {

constexpr double kPi = std::numbers::pi;

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

m::CircularResult run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_circular(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

// `part p {\n  units mm\n  op hole "h" {\n    pattern <call>\n  }\n}\n`: op 2, pattern 3 on line 4, the
// call at column 13.
std::string src_of(std::string_view call) {
  return "part p {\n  units mm\n  op hole \"h\" {\n    pattern " + std::string(call) + "\n  }\n}\n";
}

// circular(center: <c>, radius: <r>, count: <n>, start: <s>), with the columns where the four values
// start; an empty s leaves `start:` out.
struct Circ {
  std::string src;
  std::uint32_t center_col, radius_col, count_col, start_col;
};
Circ circ(std::string_view c, std::string_view r, std::string_view n, std::string_view s = "") {
  std::string call = "circular(center: " + std::string(c) + ", radius: " + std::string(r) + ", count: " + std::string(n);
  if (!s.empty()) call += ", start: " + std::string(s);
  call += ")";
  const auto cc = static_cast<std::uint32_t>(13 + 17);
  const auto rc = static_cast<std::uint32_t>(cc + c.size() + 10);
  const auto nc = static_cast<std::uint32_t>(rc + r.size() + 9);
  const auto sc = static_cast<std::uint32_t>(nc + n.size() + 9);
  return Circ{src_of(call), cc, rc, nc, sc};
}

bool all_zero(const m::CircularResult& r) {
  return near(r.center[0], 0.0) && near(r.center[1], 0.0) && near(r.radius, 0.0) && near(r.start, 0.0) &&
         r.count == 0u && r.points.empty() && !std::signbit(r.radius);
}

bool fails(std::string_view src, l::StmtId op, PatternError e, l::StmtId stmt, std::uint32_t line = 0,
           std::uint32_t col = 0, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::CircularResult r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee || !all_zero(r)) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

bool point_is(const std::array<double, 2>& p, double u, double v) { return near(p[0], u) && near(p[1], v); }

// True when error_name(E(i)) == want[i] for every i, and the names past the end are "unknown".
bool spelled(const std::vector<std::string_view>& want) {
  for (std::size_t i = 0; i < want.size(); ++i)
    if (m::error_name(static_cast<PatternError>(i)) != want[i]) return false;
  return m::error_name(static_cast<PatternError>(want.size())) == "unknown" &&
         m::error_name(static_cast<PatternError>(255)) == "unknown";
}

}  // namespace

CAD_TEST(bolt_circle) {
  const l::SyntaxTree t = parse(
      "part \"flange\" {\n"                                             // 0
      "  units mm\n"                                                    // 1
      "  op hole \"bolt[1..4]\" {\n"                                    // 2
      "    setup top\n"                                                 // 3
      "    type tapped \"M5x0.8\"\n"                                    // 4
      "    depth 10\n"                                                  // 5
      "    pattern circular(center: (50, 30), radius: 20, count: 4)\n"  // 6
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::CircularResult r = run(t, 2);
  CAD_REQUIRE(r.error == PatternError::none);
  CAD_CHECK(r.stmt == 6u && r.expr == 0u && r.eval.error == EvalError::none);
  CAD_CHECK(near(r.center[0], 50.0) && near(r.center[1], 30.0) && near(r.radius, 20.0) && near(r.start, 0.0));
  CAD_CHECK(r.count == 4u);
  CAD_REQUIRE(r.points.size() == 4u);
  // bolt[1] .. bolt[4]: counter-clockwise from +u, u turning toward v.
  CAD_CHECK(point_is(r.points[0], 70.0, 30.0) && point_is(r.points[1], 50.0, 50.0));
  CAD_CHECK(point_is(r.points[2], 30.0, 30.0) && point_is(r.points[3], 50.0, 10.0));
}

CAD_TEST(values) {
  // Argument order is free; a start angle in degrees; six instances a sixth of a turn apart.
  {
    const l::SyntaxTree t = parse(src_of("circular(start: 30deg, count: 6, radius: 2.5, center: (-1, 0.3))"));
    CAD_REQUIRE(!t.statements.empty());
    const m::CircularResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 6u && r.stmt == 3u);
    CAD_CHECK(r.count == 6u && near(r.start, kPi / 6.0) && near(r.radius, 2.5));
    for (std::uint32_t k = 0; k < 6; ++k) {
      const double a = kPi / 6.0 + static_cast<double>(k) * (kPi / 3.0);
      CAD_CHECK(point_is(r.points[k], -1.0 + 2.5 * std::cos(a), 0.3 + 2.5 * std::sin(a)));
    }
    // 30deg + 60deg is straight up.
    CAD_CHECK(point_is(r.points[1], -1.0, 2.8));
  }
  // A plain number is radians; a negative start turns clockwise first; rad as a unit.
  {
    const l::SyntaxTree t = parse(src_of("circular(center: (0, 0), radius: 10, count: 2, start: -0.5)"));
    const m::CircularResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 2u);
    CAD_CHECK(near(r.start, -0.5));
    CAD_CHECK(point_is(r.points[0], 10.0 * std::cos(-0.5), 10.0 * std::sin(-0.5)));
    CAD_CHECK(point_is(r.points[1], -10.0 * std::cos(-0.5), -10.0 * std::sin(-0.5)));
    CAD_CHECK(r.points[0][1] < 0.0 && r.points[1][1] > 0.0);
  }
  {
    const l::SyntaxTree t = parse(src_of("circular(center: (0, 0), radius: 1, count: 1, start: 0.25rad + 45deg)"));
    const m::CircularResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 1u);
    CAD_CHECK(near(r.start, 0.25 + kPi / 4.0));
    CAD_CHECK(point_is(r.points[0], std::cos(0.25 + kPi / 4.0), std::sin(0.25 + kPi / 4.0)));
  }
  // Units, the file unit, parameters, expressions; the count from an expression.
  {
    const l::SyntaxTree t = parse(
        "part p {\n  units in\n  param n = 2\n  param e = 5mm\n  param a = 90deg\n"
        "  op hole \"h\" { pattern circular(center: (1, e), radius: e * 2, count: n + 1, start: a / 2) }\n}\n");
    CAD_REQUIRE(!t.statements.empty());
    const m::CircularResult r = run(t, 5);
    CAD_REQUIRE(r.error == PatternError::none && r.stmt == 6u);
    CAD_CHECK(near(r.center[0], 25.4) && near(r.center[1], 5.0) && near(r.radius, 10.0) && near(r.start, kPi / 4.0));
    CAD_REQUIRE(r.count == 3u && r.points.size() == 3u);
    const double a2 = kPi / 4.0 + 2.0 * (2.0 * kPi / 3.0);
    CAD_CHECK(point_is(r.points[2], 25.4 + 10.0 * std::cos(a2), 5.0 + 10.0 * std::sin(a2)));
    // The radius without a unit is in the file's unit.
    const l::SyntaxTree t2 = parse("part p {\n  units in\n  op hole \"h\" { pattern circular(center: (0, 0), radius: 2, count: 1) }\n}\n");
    const m::CircularResult r2 = run(t2, 2);
    CAD_REQUIRE(r2.error == PatternError::none && r2.points.size() == 1u);
    CAD_CHECK(near(r2.radius, 50.8) && point_is(r2.points[0], 50.8, 0.0));
  }
  // One instance sits at the start angle; a start of more than a turn is taken as written.
  {
    const l::SyntaxTree t = parse(src_of("circular(center: (5, 7), radius: 3, count: 1, start: 450deg)"));
    const m::CircularResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 1u);
    CAD_CHECK(near(r.start, 2.5 * kPi) && point_is(r.points[0], 5.0, 10.0));
  }
  // The limit exactly.
  {
    const l::SyntaxTree t = parse(src_of("circular(center: (0, 0), radius: 100, count: 10000)"));
    const m::CircularResult r = run(t, 2);
    CAD_REQUIRE(r.error == PatternError::none && r.points.size() == 10000u && r.count == 10000u);
    CAD_CHECK(point_is(r.points[0], 100.0, 0.0) && point_is(r.points[2500], 0.0, 100.0) &&
              point_is(r.points[5000], -100.0, 0.0) && point_is(r.points[7500], 0.0, -100.0));
    // Each point is computed from its own index, so the last is one step short of the first — no sum
    // of steps drifting around the circle.
    const double a = 9999.0 * (2.0 * kPi / 10000.0);
    CAD_CHECK(point_is(r.points[9999], 100.0 * std::cos(a), 100.0 * std::sin(a)));
  }
}

CAD_TEST(statement_errors) {
  const char* ok = "circular(center: (0, 0), radius: 1, count: 1)";
  CAD_CHECK(fails("part p { op hole \"h\" { depth 8 } }", 1, PatternError::missing, 1));
  CAD_CHECK(fails(std::string("part p { op hole \"h\" { x { pattern ") + ok + " } } }", 1, PatternError::missing, 1));
  CAD_CHECK(fails("part p { op hole \"h\" { pattern a; depth 1; pattern b } }", 1, PatternError::duplicate, 4));
  for (const char* call : {"", "circular", "= circular(center: (0, 0), radius: 1, count: 1)",
                           "circular(center: (0, 0), radius: 1, count: 1) { }",
                           "circular(center: (0, 0), radius: 1, count: 1) extra", "(1, 2)", "\"circular\"",
                           "a.circular(count: 1)", "circular(center: (0, 0), radius: 1, count: 1)(2)"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::bad_form, 3));
  }
  for (const char* call : {"grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))", "Circular(center: (0, 0), radius: 1, count: 1)",
                           "circle(center: (0, 0), radius: 1, count: 1)", "points((0, 0), (1, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::unknown_pattern, 3, 4, 13));
  }
  for (const char* call : {"circular()", "circular(center: (0, 0), radius: 1)", "circular(center: (0, 0), count: 1)",
                           "circular(radius: 1, count: 1)", "circular(radius: 1, count: 1, start: 0)",
                           "circular(center: (0, 0), radius: 1, count: 1, center: (0, 0))",
                           "circular(center: (0, 0), radius: 1, count: 1, start: 0, start: 0)",
                           "circular(center: (0, 0), radius: 1, count: 1, angle: 0)",
                           "circular(center: (0, 0), radius: 1, count: 1, 0)", "circular((0, 0), 1, 1)",
                           "circular(center: (0, 0), diameter: 2, count: 1)",
                           "circular(Center: (0, 0), radius: 1, count: 1)"}) {
    CAD_CHECK(fails(src_of(call), 2, PatternError::bad_args, 3, 4, 13));
  }
  // The valid form does pass through this helper's sources.
  const l::SyntaxTree t = parse(src_of(ok));
  CAD_CHECK(!t.statements.empty() && run(t, 2).error == PatternError::none);
}

CAD_TEST(value_errors) {
  // center: a pair of finite lengths.
  for (const char* c : {"5", "(1, 2, 3)", "f(1, 2)", "\"a\""}) {
    const Circ g = circ(c, "1", "1");
    CAD_CHECK(fails(g.src, 2, PatternError::not_pair, 3, 4, g.center_col));
  }
  {
    const Circ g = circ("(1, nope)", "1", "1");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.center_col + 4, EvalError::unknown_name));
    const Circ h = circ("(30deg, 1)", "1", "1");
    CAD_CHECK(fails(h.src, 2, PatternError::not_length, 3, 4, h.center_col + 1));
    const Circ i = circ("(1, 1mm * 1mm)", "1", "1");
    CAD_CHECK(fails(i.src, 2, PatternError::not_length, 3, 4, i.center_col + 4));
    // evaluate never returns a value that is not finite, so only the file's unit factor can make one.
    CAD_CHECK(fails("part p {\n  units ft\n  op hole \"h\" {\n    pattern circular(center: (0, 1e307), radius: 1, "
                    "count: 1)\n  }\n}\n",
                    2, PatternError::not_finite, 3, 4, 34));
    const Circ j = circ("(1e308 * 10, 1)", "1", "1");
    CAD_CHECK(fails(j.src, 2, PatternError::eval, 3, 4, j.center_col + 1, EvalError::not_finite));
  }
  // radius: a finite length greater than 0.
  {
    const Circ g = circ("(0, 0)", "nope", "1");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.radius_col, EvalError::unknown_name));
    const Circ h = circ("(0, 0)", "30deg", "1");
    CAD_CHECK(fails(h.src, 2, PatternError::not_length, 3, 4, h.radius_col));
    const Circ p = circ("(0, 0)", "(1, 2)", "1");
    CAD_CHECK(!parse(p.src).statements.empty() && run(parse(p.src), 2).error != PatternError::none);
    for (const char* r : {"0", "-1", "0mm", "-0", "5 - 5"}) {
      const Circ i = circ("(0, 0)", r, "1");
      CAD_CHECK(fails(i.src, 2, PatternError::not_positive, 3, 4, i.radius_col));
    }
    CAD_CHECK(fails("part p {\n  units ft\n  op hole \"h\" {\n    pattern circular(center: (0, 0), radius: 1e307, "
                    "count: 1)\n  }\n}\n",
                    2, PatternError::not_positive, 3, 4, 46));
  }
  // count: a whole plain number from 1 to kMaxPatternInstances.
  {
    const Circ g = circ("(0, 0)", "1", "nope");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.count_col, EvalError::unknown_name));
    for (const char* n : {"0", "-2", "2.5", "3mm", "2deg", "10001", "1e300", "0.999"}) {
      const Circ h = circ("(0, 0)", "1", n);
      CAD_CHECK(fails(h.src, 2, PatternError::not_count, 3, 4, h.count_col));
    }
  }
  // start: a finite angle or plain number.
  {
    const Circ g = circ("(0, 0)", "1", "1", "nope");
    CAD_CHECK(fails(g.src, 2, PatternError::eval, 3, 4, g.start_col, EvalError::unknown_name));
    for (const char* s : {"5mm", "30deg * 30deg", "1deg * 1mm", "1 / 1mm"}) {
      const Circ h = circ("(0, 0)", "1", "1", s);
      CAD_CHECK(fails(h.src, 2, PatternError::not_angle, 3, 4, h.start_col));
    }
    // A start that overflows is evaluate's error; a huge finite one is taken as written.
    const Circ i = circ("(0, 0)", "1", "1", "1e308 * 10");
    CAD_CHECK(fails(i.src, 2, PatternError::eval, 3, 4, i.start_col, EvalError::not_finite));
    const Circ j = circ("(0, 0)", "1", "1", "1e300");
    CAD_CHECK(!parse(j.src).statements.empty() && run(parse(j.src), 2).error == PatternError::none);
  }
}

CAD_TEST(error_order) {
  // center, then radius, then count, then start, whatever order they were written in; within the
  // centre the first component first.
  {
    const std::string src = src_of("circular(start: 5mm, count: 0, radius: -1, center: (1deg, nope))");
    // The call is at column 13: start's value at 29, count's at 41, radius's at 52, the centre at 64.
    CAD_CHECK(fails(src, 2, PatternError::not_length, 3, 4, 65));
  }
  {
    const std::string src = src_of("circular(start: 5mm, count: 0, radius: -1, center: (1, 1))");
    CAD_CHECK(fails(src, 2, PatternError::not_positive, 3, 4, 52));
  }
  {
    const std::string src = src_of("circular(start: 5mm, count: 0, radius: 1, center: (1, 1))");
    CAD_CHECK(fails(src, 2, PatternError::not_count, 3, 4, 41));
  }
  {
    const std::string src = src_of("circular(start: 5mm, count: 1, radius: 1, center: (1, 1))");
    CAD_CHECK(fails(src, 2, PatternError::not_angle, 3, 4, 29));
  }
  // The argument list is checked before any value.
  CAD_CHECK(fails(src_of("circular(center: 5, radius: nope, count: 0, bogus: 1)"), 2, PatternError::bad_args, 3, 4, 13));
}

CAD_TEST(names) {
  CAD_CHECK(spelled({"none", "missing", "duplicate", "bad_form", "unknown_pattern", "bad_args", "not_pair", "eval",
                     "not_length", "not_finite", "not_positive", "not_count", "too_many", "not_angle"}));
  CAD_CHECK(m::error_name(PatternError::not_angle) == "not_angle");
  CAD_CHECK(static_cast<int>(PatternError::not_angle) == 13 && static_cast<int>(PatternError::too_many) == 12);
}
