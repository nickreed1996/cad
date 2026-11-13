// op_args_test.cpp — acceptance tests for T-122: op_setup and op_length in cad/model/op_args.hpp.
//
// - the SPEC §0 bracket: each op's setup resolves to `top`, depths 1, 8 and 10 mm, corner_radius 3;
// - op_setup: the index into the setup list, several setups, the statement may come anywhere in the op
//   block, nested blocks are not searched; errors with the statement: missing, duplicate, bad forms,
//   unknown setup (also with an empty list); index 0 on error;
// - op_length: units on the number, the file unit for plain numbers, parameters, expressions, any keyword;
//   errors with statement, argument and evaluate's result: missing, duplicate, bad forms, evaluation
//   errors, not a length, not finite and positive; mm 0 on error.
#include "cad/model/op_args.hpp"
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
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::ArgError;
using m::EvalError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

std::vector<m::SetupRecord> setups_of(const l::SyntaxTree& t) {
  const m::SetupsResult r = m::collect_setups(t, t.root);
  return r.error == m::SetupsError::none ? r.setups : std::vector<m::SetupRecord>{};
}

// op_length on statement op of the root, with the root's parameters and file unit (mm when it has none).
m::LengthArg length(const l::SyntaxTree& t, l::StmtId op, std::string_view keyword) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::op_length(t, op, keyword, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

bool setup_fails(std::string_view src, l::StmtId op, ArgError e, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const std::vector<m::SetupRecord> s = setups_of(t);
  const m::SetupRef r = m::op_setup(t, op, std::span<const m::SetupRecord>(s.data(), s.size()));
  return r.error == e && r.stmt == stmt && r.index == 0u;
}

// Success with mm (bit for bit) at statement stmt, expr 0.
bool length_is(std::string_view src, l::StmtId op, std::string_view keyword, double mm, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::LengthArg r = length(t, op, keyword);
  return r.error == ArgError::none && same(r.mm, mm) && r.stmt == stmt && r.expr == 0u &&
         r.eval.error == EvalError::none;
}

// A failure with error e at statement stmt; when col > 0, expr must be the node starting at that line and
// column, otherwise expr must be 0.
bool length_fails(std::string_view src, l::StmtId op, ArgError e, l::StmtId stmt, std::uint32_t line = 0,
                  std::uint32_t col = 0, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::LengthArg r = length(t, op, "depth");
  if (r.error != e || r.stmt != stmt || !same(r.mm, 0.0) || r.eval.error != ee) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

}  // namespace

CAD_TEST(bracket) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"                                         // 0
      "  units mm\n"                                                 // 1
      "  process mill_3axis { stock block(100, 60, 20) }\n"          // 2, 3
      "  setup top { access +Z }\n"                                  // 4, 5
      "  op face_mill \"top_face\" {\n"                              // 6
      "    setup top\n"                                              // 7
      "    depth 1\n"                                                // 8
      "  }\n"
      "  op pocket \"cable_slot\" {\n"                               // 9
      "    setup top\n"                                              // 10
      "    profile rect(center: (50, 30), size: (40, 12))\n"         // 11
      "    depth 8\n"                                                // 12
      "    corner_radius 3\n"                                        // 13
      "  }\n"
      "  op hole \"mount[1..4]\" {\n"                                // 14
      "    setup top\n"                                              // 15
      "    type tapped \"M5x0.8\"\n"                                 // 16
      "    depth 10\n"                                               // 17
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"  // 18
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const std::vector<m::SetupRecord> s = setups_of(t);
  CAD_REQUIRE(s.size() == 1u);
  const std::span<const m::SetupRecord> list(s.data(), s.size());
  const l::StmtId ops[3] = {6, 9, 14};
  const l::StmtId setup_stmts[3] = {7, 10, 15};
  const l::StmtId depth_stmts[3] = {8, 12, 17};
  const double depths[3] = {1.0, 8.0, 10.0};
  for (int k = 0; k < 3; ++k) {
    const m::SetupRef r = m::op_setup(t, ops[k], list);
    CAD_CHECK(r.error == ArgError::none && r.index == 0u && r.stmt == setup_stmts[k]);
    const m::LengthArg d = length(t, ops[k], "depth");
    CAD_CHECK(d.error == ArgError::none && same(d.mm, depths[k]) && d.stmt == depth_stmts[k] && d.expr == 0u);
  }
  const m::LengthArg cr = length(t, 9, "corner_radius");
  CAD_CHECK(cr.error == ArgError::none && same(cr.mm, 3.0) && cr.stmt == 13u);
  // The face mill has no corner radius.
  const m::LengthArg none = length(t, 6, "corner_radius");
  CAD_CHECK(none.error == ArgError::missing && none.stmt == 6u && same(none.mm, 0.0) && none.expr == 0u);
}

CAD_TEST(setup_index) {
  const l::SyntaxTree t = parse(
      "part p {\n"                                    // 0
      "  setup top { access +Z }\n"                   // 1, 2
      "  setup bottom { access -Z }\n"                // 3, 4
      "  setup side { access +X }\n"                  // 5, 6
      "  op pocket \"a\" { depth 2; setup side }\n"   // 7, 8, 9
      "  op pocket \"b\" { setup bottom }\n"          // 10, 11
      "  op pocket \"c\" {\n"                         // 12
      "    depth 1\n"                                 // 13
      "    profile rect(size: (1, 1))\n"              // 14
      "    setup top\n"                               // 15
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const std::vector<m::SetupRecord> s = setups_of(t);
  CAD_REQUIRE(s.size() == 3u);
  const std::span<const m::SetupRecord> list(s.data(), s.size());
  const m::SetupRef a = m::op_setup(t, 7, list);
  CAD_CHECK(a.error == ArgError::none && a.index == 2u && a.stmt == 9u);
  const m::SetupRef b = m::op_setup(t, 10, list);
  CAD_CHECK(b.error == ArgError::none && b.index == 1u && b.stmt == 11u);
  const m::SetupRef c = m::op_setup(t, 12, list);
  CAD_CHECK(c.error == ArgError::none && c.index == 0u && c.stmt == 15u);
  // The list need not come from collect_setups: the first record with the name wins.
  std::vector<m::SetupRecord> mine(3);
  mine[0].name = "x";
  mine[1].name = "side";
  mine[2].name = "side";
  const m::SetupRef d = m::op_setup(t, 7, std::span<const m::SetupRecord>(mine.data(), mine.size()));
  CAD_CHECK(d.error == ArgError::none && d.index == 1u && d.stmt == 9u);
}

CAD_TEST(setup_errors) {
  // Missing: stmt is the op. A setup statement in a nested block of the op does not count.
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { depth 1 } }", 3, ArgError::missing, 3));
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { } }", 3, ArgError::missing, 3));
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { profile { setup top } } }", 3,
                        ArgError::missing, 3));
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" }", 3, ArgError::missing, 3));
  // Duplicate: the second one, even when it is the same setup and before the first's form is looked at.
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { setup top; depth 1; setup top } }", 3,
                        ArgError::duplicate, 6));
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { setup; setup top } }", 3,
                        ArgError::duplicate, 5));
  // Bad forms.
  for (const char* st : {"setup", "setup top bottom", "setup \"top\"", "setup top = 1", "setup = top", "setup top { }",
                         "setup a.top", "setup -top", "setup +top", "setup top(1)", "setup top[1]", "setup (top, 1)",
                         "setup 1"}) {
    const std::string src = std::string("part p {\n  setup top { access +Z }\n  op pocket \"a\" {\n    ") + st +
                            "\n  }\n}\n";
    CAD_CHECK(setup_fails(src, 3, ArgError::bad_form, 4));
  }
  // Unknown: names are compared exactly.
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { setup Top } }", 3,
                        ArgError::unknown_setup, 4));
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { setup top2 } }", 3,
                        ArgError::unknown_setup, 4));
  CAD_CHECK(setup_fails("part p { setup top { access +Z }\n op pocket \"a\" { setup to } }", 3,
                        ArgError::unknown_setup, 4));
  CAD_CHECK(setup_fails("part p { op pocket \"a\" { setup top } }", 1, ArgError::unknown_setup, 2));
  // A setup declared inside the op is not in the list.
  CAD_CHECK(setup_fails("part p { op pocket \"a\" { setup top\n setup2 top { access +Z } } }", 1,
                        ArgError::unknown_setup, 2));
}

CAD_TEST(lengths) {
  // Units on the number; plain numbers in the file unit.
  CAD_CHECK(length_is("part p { op pocket \"a\" { depth 8 } }", 1, "depth", 8.0, 2));
  CAD_CHECK(length_is("part p { units in\n op pocket \"a\" { depth 0.5 } }", 2, "depth", 0.5 * 25.4, 3));
  CAD_CHECK(length_is("part p { units in\n op pocket \"a\" { depth 3mm } }", 2, "depth", 3.0, 3));
  CAD_CHECK(length_is("part p { units mm\n op pocket \"a\" { depth 1in } }", 2, "depth", 25.4, 3));
  CAD_CHECK(length_is("part p { units cm\n op pocket \"a\" { depth 0.25 } }", 2, "depth", 2.5, 3));
  // Parameters and expressions.
  CAD_CHECK(length_is("part p {\n  units in\n  param d = 2\n  op pocket \"a\" { depth d / 4 }\n}\n", 3, "depth",
                      0.5 * 25.4, 4));
  CAD_CHECK(length_is("part p {\n  param d = 4mm\n  op pocket \"a\" { depth (d + 1mm) * 2 }\n}\n", 2, "depth", 10.0,
                      3));
  // Any keyword; other statements anywhere in the op block are skipped.
  CAD_CHECK(length_is("part p { op pocket \"a\" { setup top; corner_radius 3; depth 8 } }", 1, "corner_radius", 3.0,
                      3));
  CAD_CHECK(length_is("part p { op pocket \"a\" { setup top; corner_radius 3; depth 8 } }", 1, "depth", 8.0, 4));
  CAD_CHECK(length_is("part p { op hole \"h\" { depth 1e-3 } }", 1, "depth", 1e-3, 2));
  // Nested ops or blocks can be asked for their own statements.
  CAD_CHECK(length_is("part p { op pocket \"a\" { profile { depth 2 }\n depth 5 } }", 2, "depth", 2.0, 3));
}

CAD_TEST(length_errors) {
  // Missing (stmt the op), nested blocks not searched; duplicates.
  CAD_CHECK(length_fails("part p { op pocket \"a\" { setup top } }", 1, ArgError::missing, 1));
  CAD_CHECK(length_fails("part p { op pocket \"a\" { profile { depth 2 } } }", 1, ArgError::missing, 1));
  CAD_CHECK(length_fails("part p { op pocket \"a\" { depths 2 } }", 1, ArgError::missing, 1));
  CAD_CHECK(length_fails("part p { op pocket \"a\" { depth 2; setup t; depth 2 } }", 1, ArgError::duplicate, 4));
  CAD_CHECK(length_fails("part p { op pocket \"a\" { depth; depth 2 } }", 1, ArgError::duplicate, 3));
  // Bad forms.
  for (const char* st : {"depth", "depth 1 2", "depth = 1", "depth 1 = 2", "depth 1 { }", "depth { }"}) {
    const std::string src = std::string("part p {\n  op pocket \"a\" {\n    ") + st + "\n  }\n}\n";
    CAD_CHECK(length_fails(src, 1, ArgError::bad_form, 2));
  }
  //          1         2
  // 1234567890123456789012
  //     depth 1
  const auto src = [](std::string_view arg, std::string_view pre = "") {
    return "part p {\n" + std::string(pre) + "  op pocket \"a\" {\n    depth " + std::string(arg) + "\n  }\n}\n";
  };
  // Evaluation errors: expr is the argument (the root), whichever node evaluate stopped at.
  CAD_CHECK(length_fails(src("w"), 1, ArgError::eval, 2, 3, 11, EvalError::unknown_name));
  CAD_CHECK(length_fails(src("2 * w"), 1, ArgError::eval, 2, 3, 11, EvalError::unknown_name));
  CAD_CHECK(length_fails(src("2parsec"), 1, ArgError::eval, 2, 3, 11, EvalError::unknown_unit));
  CAD_CHECK(length_fails(src("1mm + 1deg"), 1, ArgError::eval, 2, 3, 11, EvalError::dim_mismatch));
  CAD_CHECK(length_fails(src("1 / 0"), 1, ArgError::eval, 2, 3, 11, EvalError::division_by_zero));
  CAD_CHECK(length_fails(src("\"deep\""), 1, ArgError::eval, 2, 3, 11, EvalError::unsupported));
  CAD_CHECK(length_fails(src("thru"), 1, ArgError::eval, 2, 3, 11, EvalError::unknown_name));
  CAD_CHECK(length_fails(src("(1, 2)"), 1, ArgError::eval, 2, 3, 11, EvalError::unsupported));
  // Not a length.
  CAD_CHECK(length_fails(src("10deg"), 1, ArgError::not_length, 2, 3, 11));
  CAD_CHECK(length_fails(src("2mm * 2mm"), 1, ArgError::not_length, 2, 3, 11));
  CAD_CHECK(length_fails(src("a", "  param a = 1rad\n"), 2, ArgError::not_length, 3, 4, 11));
  // Not finite and positive.
  CAD_CHECK(length_fails(src("0"), 1, ArgError::not_positive, 2, 3, 11));
  CAD_CHECK(length_fails(src("-0"), 1, ArgError::not_positive, 2, 3, 11));
  CAD_CHECK(length_fails(src("-1"), 1, ArgError::not_positive, 2, 3, 11));
  CAD_CHECK(length_fails(src("0mm"), 1, ArgError::not_positive, 2, 3, 11));
  CAD_CHECK(length_fails(src("1mm - 2mm"), 1, ArgError::not_positive, 2, 3, 11));
  CAD_CHECK(length_fails(src("a", "  param a = -2in\n"), 2, ArgError::not_positive, 3, 4, 11));
  // Finite in the file unit, infinite in mm.
  const l::SyntaxTree t = parse("part p {\n  units ft\n  op pocket \"a\" {\n    depth 1e307\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::LengthArg r = length(t, 2, "depth");
  CAD_CHECK(r.error == ArgError::not_positive && r.stmt == 3u && same(r.mm, 0.0) && t.exprs[r.expr].line == 4u &&
            t.exprs[r.expr].column == 11u);
}
