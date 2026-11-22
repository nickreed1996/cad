// profile_circle_test.cpp — acceptance tests for T-206: read_circle in cad/model/profile_circle.hpp
// (SPEC §4.2.4: the inline profile `circle`).
//
// - circle(center: (50, 30), diameter: 12) in mm, with the statement id;
// - argument order free; units, the file unit for plain numbers, parameters, expressions; negative
//   and zero centers; other statements in the op skipped;
// - errors with statement, node and evaluate's result: missing, duplicate, bad statement forms, unknown
//   shapes (rect too), bad argument lists, a center that is not a pair, evaluation errors, not
//   lengths, centers not finite, a diameter not finite and positive; the order (center before
//   diameter, u before v); fields reset.
#include "cad/model/profile_circle.hpp"
#include "cad_test.hpp"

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
using m::ProfileError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

// read_circle on op statement `op` of the root's tree, with the root's parameters and file unit (mm when
// it has none).
m::CircleResult run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_circle(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

bool circle_is(std::string_view src, l::StmtId op, double cu, double cv, double d, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::CircleResult r = run(t, op);
  return r.error == ProfileError::none && same(r.center[0], cu) && same(r.center[1], cv) && same(r.diameter, d) &&
         r.stmt == stmt && r.expr == 0u && r.eval.error == EvalError::none;
}

// The part `part p {\n  units mm\n<pre>  op pocket "a" {\n    profile <call>\n  }\n}\n`: the op is
// statement 2 + (statements in pre), the profile the next one, on line 4 + (lines in pre); the call
// starts at column 13.
std::string src_of(std::string_view call, std::string_view pre = "") {
  return "part p {\n  units mm\n" + std::string(pre) + "  op pocket \"a\" {\n    profile " + std::string(call) +
         "\n  }\n}\n";
}

// A failure with error e at statement stmt (op 2, profile 3 when pre is empty); when col > 0, expr must
// be the node starting at that line and column, otherwise expr must be 0.
bool fails(std::string_view src, l::StmtId op, ProfileError e, l::StmtId stmt, std::uint32_t line = 0,
           std::uint32_t col = 0, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::CircleResult r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee) return false;
  if (!same(r.center[0], 0.0) || !same(r.center[1], 0.0) || !same(r.diameter, 0.0)) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

}  // namespace

CAD_TEST(round_pocket) {
  const l::SyntaxTree t = parse(
      "part \"plate\" {\n"                                   // 0
      "  units mm\n"                                         // 1
      "  setup top { access +Z }\n"                          // 2, 3
      "  op pocket \"boss_seat\" {\n"                        // 4
      "    setup top\n"                                      // 5
      "    profile circle(center: (50, 30), diameter: 12)\n" // 6
      "    depth 8\n"                                        // 7
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::CircleResult r = run(t, 4);
  CAD_REQUIRE(r.error == ProfileError::none);
  CAD_CHECK(same(r.center[0], 50.0) && same(r.center[1], 30.0) && same(r.diameter, 12.0));
  CAD_CHECK(r.stmt == 6u && r.expr == 0u);
}

CAD_TEST(values) {
  // Argument order is free.
  CAD_CHECK(circle_is(src_of("circle(diameter: 12, center: (50, 30))"), 2, 50.0, 30.0, 12.0, 3));
  // Units, the file unit, parameters, expressions; negative and zero centers.
  CAD_CHECK(circle_is("part p {\n  units in\n  op pocket \"a\" { profile circle(center: (1, 2mm), diameter: 1cm) }\n}\n",
                      2, 25.4, 2.0, 10.0, 3));
  CAD_CHECK(circle_is("part p {\n  units in\n  op pocket \"a\" { profile circle(center: (1mm, 2), diameter: 0.5) }\n}\n",
                      2, 1.0, 2.0 * 25.4, 0.5 * 25.4, 3));
  CAD_CHECK(circle_is("part p {\n  param w = 40\n  param c = 5mm\n"
                      "  op pocket \"a\" { profile circle(center: (c * 2, -c), diameter: w / 4 + 2) }\n}\n",
                      3, 10.0, -5.0, 12.0, 4));
  CAD_CHECK(circle_is(src_of("circle(center: (0, -0), diameter: 1e-3)"), 2, 0.0, -0.0, 1e-3, 3));
  CAD_CHECK(circle_is(src_of("circle(center: ((1 + 2), (3)), diameter: (4))"), 2, 3.0, 3.0, 4.0, 3));
  CAD_CHECK(circle_is(src_of("circle(center: (-50, -30), diameter: 1e4)"), 2, -50.0, -30.0, 1e4, 3));
  // Other statements anywhere in the op block.
  CAD_CHECK(circle_is("part p { op pocket \"a\" { setup top; depth 8; profile circle(center: (1, 2), diameter: 3); x } }",
                      1, 1.0, 2.0, 3.0, 4));
}

CAD_TEST(statement_errors) {
  // Missing (stmt the op; nested blocks not searched) and duplicate (the second).
  CAD_CHECK(fails("part p { op pocket \"a\" { depth 8 } }", 1, ProfileError::missing, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" { sketch { profile circle(center: (1, 2), diameter: 3) } } }", 1,
                  ProfileError::missing, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" { profile circle(center: (1, 2), diameter: 3); depth 1; profile x } }", 1,
                  ProfileError::duplicate, 4));
  CAD_CHECK(fails("part p { op pocket \"a\" { profile; profile circle(center: (1, 2), diameter: 3) } }", 1,
                  ProfileError::duplicate, 3));
  // Statement forms.
  for (const char* call : {"", "circle", "circle(center: (1, 2), diameter: 3) extra", "= circle(center: (1, 2), diameter: 3)",
                           "circle(center: (1, 2), diameter: 3) { }", "(1, 2)", "\"circle\"", "a.circle(center: (1, 2))",
                           "circle(center: (1, 2), diameter: 3)(5)", "circle(center: (1, 2), diameter: 3) = 1"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::bad_form, 3));
  }
}

CAD_TEST(shape_and_argument_errors) {
  // Unknown shapes (expr = the call): this reader knows `circle` only.
  for (const char* call : {"rect(center: (1, 2), size: (3, 4))", "Circle(center: (1, 2), diameter: 3)",
                           "circ(center: (1, 2), diameter: 3)", "polygon((0, 0), (1, 0), (0, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::unknown_shape, 3, 4, 13));
  }
  // Argument lists (expr = the call).
  for (const char* call : {"circle()", "circle(center: (1, 2))", "circle(diameter: 3)", "circle((1, 2), 3)",
                           "circle(center: (1, 2), 3)", "circle(center: (1, 2), diameter: 3, depth: 5)",
                           "circle(center: (1, 2), center: (1, 2), diameter: 3)", "circle(centre: (1, 2), diameter: 3)",
                           "circle(center: (1, 2), diameter: 3, diameter: 3)", "circle(center: (1, 2), Diameter: 3)",
                           "circle(center: (1, 2), radius: 3)", "circle(center: (1, 2), d: 3)"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::bad_args, 3, 4, 13));
  }
}

CAD_TEST(value_errors) {
  //          1         2         3         4         5
  // 12345678901234567890123456789012345678901234567890
  //     profile circle(center: (50, 30), diameter: 12)
  const auto circle = [](std::string_view center, std::string_view diameter) {
    return src_of("circle(center: " + std::string(center) + ", diameter: " + std::string(diameter) + ")");
  };
  // The center is not a pair (expr = the value, column 28).
  CAD_CHECK(fails(circle("50", "12"), 2, ProfileError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(circle("(50, 30, 0)", "12"), 2, ProfileError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(circle("f(50, 30)", "12"), 2, ProfileError::not_pair, 3, 4, 28));
  // The center comes first, whatever order they are written in: a bad center wins over a bad diameter.
  CAD_CHECK(fails(circle("50", "w"), 2, ProfileError::not_pair, 3, 4, 28));
  CAD_CHECK(fails(src_of("circle(diameter: w, center: 50)"), 2, ProfileError::not_pair, 3, 4, 41));
  CAD_CHECK(fails(circle("(50, w)", "v"), 2, ProfileError::eval, 3, 4, 33, EvalError::unknown_name));
  // Evaluation errors at the component; the first component first.
  CAD_CHECK(fails(circle("(w, 30)", "12"), 2, ProfileError::eval, 3, 4, 29, EvalError::unknown_name));
  CAD_CHECK(fails(circle("(50, w)", "12"), 2, ProfileError::eval, 3, 4, 33, EvalError::unknown_name));
  CAD_CHECK(fails(circle("(v, w)", "12"), 2, ProfileError::eval, 3, 4, 29, EvalError::unknown_name));
  CAD_CHECK(fails(circle("(2 * w, 30)", "12"), 2, ProfileError::eval, 3, 4, 29, EvalError::unknown_name));
  CAD_CHECK(fails(circle("(50, 30)", "1 / 0"), 2, ProfileError::eval, 3, 4, 48, EvalError::division_by_zero));
  CAD_CHECK(fails(circle("(50, 30)", "2parsec"), 2, ProfileError::eval, 3, 4, 48, EvalError::unknown_unit));
  // A diameter written as a pair is not a number: evaluate refuses it.
  CAD_CHECK(fails(circle("(50, 30)", "(12, 12)"), 2, ProfileError::eval, 3, 4, 48, EvalError::unsupported));
  // Not lengths.
  CAD_CHECK(fails(circle("(50deg, 30)", "12"), 2, ProfileError::not_length, 3, 4, 29));
  CAD_CHECK(fails(circle("(50, 30)", "2mm * 6mm"), 2, ProfileError::not_length, 3, 4, 48));
  CAD_CHECK(fails(circle("(50, 30)", "45deg"), 2, ProfileError::not_length, 3, 4, 48));
  // The diameter must be finite and positive; the center only finite.
  CAD_CHECK(fails(circle("(50, 30)", "0"), 2, ProfileError::not_positive, 3, 4, 48));
  CAD_CHECK(fails(circle("(50, 30)", "-0"), 2, ProfileError::not_positive, 3, 4, 48));
  CAD_CHECK(fails(circle("(50, 30)", "-12"), 2, ProfileError::not_positive, 3, 4, 48));
  CAD_CHECK(fails(circle("(50, 30)", "1mm - 2mm"), 2, ProfileError::not_positive, 3, 4, 48));
  // Finite in the file unit, infinite in mm.
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"a\" {\n    profile circle(center: (1e307, 30), diameter: 12)\n"
                  "  }\n}\n",
                  2, ProfileError::not_finite, 3, 4, 29));
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"a\" {\n    profile circle(center: (5, 1e307), diameter: 12)\n"
                  "  }\n}\n",
                  2, ProfileError::not_finite, 3, 4, 32));
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"a\" {\n    profile circle(center: (5, 30), diameter: 1e307)\n"
                  "  }\n}\n",
                  2, ProfileError::not_positive, 3, 4, 47));
}
