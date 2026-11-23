// profile_slot_test.cpp — acceptance tests for T-211: read_slot in cad/model/profile.hpp (SPEC §4.2.4:
// the inline profile `slot`). read_slot reads `slot(center: ..., size: ...)` by read_rect's rules, so
// the cases are read_rect's (profile_test.cpp) with the other shape name, plus:
// - each reader refuses the other's shape (unknown_shape, at the call), and one statement read by
//   both gives the same values;
// - a square or a slot longer in v than in u reads as written (the ring decides what it means).
//
// - a slot pocket: slot(center: (50, 30), size: (40, 12)) in mm, with the statement id;
// - argument order free; units on components, the file unit for plain numbers, parameters, expressions;
//   negative and zero centers; other statements in the op skipped;
// - errors with statement, node and evaluate's result: missing, duplicate, bad statement forms, unknown
//   shapes, bad argument lists, values that are not pairs, evaluation errors, not lengths, centers not
//   finite, sizes not finite and positive; the order (center before size, u before v); fields reset.
#include "cad/model/profile.hpp"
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

// read_slot on op statement `op` of the root's tree, with the root's parameters and file unit (mm when
// it has none).
m::RectResult run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_slot(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

bool slot_is(std::string_view src, l::StmtId op, double cu, double cv, double su, double sv, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::RectResult r = run(t, op);
  return r.error == ProfileError::none && same(r.center[0], cu) && same(r.center[1], cv) && same(r.size[0], su) &&
         same(r.size[1], sv) && r.stmt == stmt && r.expr == 0u && r.eval.error == EvalError::none;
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
  const m::RectResult r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee) return false;
  if (!same(r.center[0], 0.0) || !same(r.center[1], 0.0) || !same(r.size[0], 0.0) || !same(r.size[1], 0.0)) {
    return false;
  }
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

}  // namespace

CAD_TEST(bracket_pocket) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"                                 // 0
      "  units mm\n"                                         // 1
      "  setup top { access +Z }\n"                          // 2, 3
      "  op pocket \"cable_slot\" {\n"                       // 4
      "    setup top\n"                                      // 5
      "    profile slot(center: (50, 30), size: (40, 12))\n" // 6
      "    depth 8\n"                                        // 7
      "    width 3\n"                                        // 8
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::RectResult r = run(t, 4);
  CAD_REQUIRE(r.error == ProfileError::none);
  CAD_CHECK(same(r.center[0], 50.0) && same(r.center[1], 30.0) && same(r.size[0], 40.0) && same(r.size[1], 12.0));
  CAD_CHECK(r.stmt == 6u && r.expr == 0u);
}

CAD_TEST(values) {
  // Argument order is free.
  CAD_CHECK(slot_is(src_of("slot(size: (40, 12), center: (50, 30))"), 2, 50.0, 30.0, 40.0, 12.0, 3));
  // Units, the file unit, parameters, expressions; negative and zero centers.
  CAD_CHECK(slot_is("part p {\n  units in\n  op pocket \"a\" { profile slot(center: (1, 2mm), size: (0.5, 1cm)) }\n}\n",
                    2, 25.4, 2.0, 0.5 * 25.4, 10.0, 3));
  CAD_CHECK(slot_is("part p {\n  param w = 40\n  param c = 5mm\n"
                    "  op pocket \"a\" { profile slot(center: (c * 2, -c), size: (w, w / 4 + 2)) }\n}\n",
                    3, 10.0, -5.0, 40.0, 12.0, 4));
  CAD_CHECK(slot_is(src_of("slot(center: (0, -0), size: (1e-3, 1e4))"), 2, 0.0, -0.0, 1e-3, 1e4, 3));
  CAD_CHECK(slot_is(src_of("slot(center: ((1 + 2), (3)), size: ((4), 5))"), 2, 3.0, 3.0, 4.0, 5.0, 3));
  // Other statements anywhere in the op block.
  CAD_CHECK(slot_is("part p { op pocket \"a\" { setup top; depth 8; profile slot(center: (1, 2), size: (3, 4)); x } }",
                    1, 1.0, 2.0, 3.0, 4.0, 4));
}

CAD_TEST(statement_errors) {
  // Missing (stmt the op; nested blocks not searched) and duplicate (the second).
  CAD_CHECK(fails("part p { op pocket \"a\" { depth 8 } }", 1, ProfileError::missing, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" { sketch { profile slot(center: (1, 2), size: (3, 4)) } } }", 1,
                  ProfileError::missing, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" { profile slot(center: (1, 2), size: (3, 4)); depth 1; profile x } }", 1,
                  ProfileError::duplicate, 4));
  CAD_CHECK(fails("part p { op pocket \"a\" { profile; profile slot(center: (1, 2), size: (3, 4)) } }", 1,
                  ProfileError::duplicate, 3));
  // Statement forms.
  for (const char* call : {"", "slot", "slot(center: (1, 2), size: (3, 4)) extra", "= slot(center: (1, 2), size: (3, 4))",
                           "slot(center: (1, 2), size: (3, 4)) { }", "(1, 2)", "\"slot\"", "a.slot(center: (1, 2))",
                           "slot(center: (1, 2), size: (3, 4))(5)", "slot(center: (1, 2), size: (3, 4)) = 1"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::bad_form, 3));
  }
}

CAD_TEST(shape_and_argument_errors) {
  // Unknown shapes (expr = the call).
  for (const char* call : {"circle(center: (1, 2), d: 3)", "Slot(center: (1, 2), size: (3, 4))",
                           "slots(center: (1, 2), size: (3, 4))", "rect(center: (1, 2), size: (3, 4))",
                           "slo(center: (1, 2), size: (3, 4))", "polygon((0, 0), (1, 0), (0, 1))"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::unknown_shape, 3, 4, 13));
  }
  // Argument lists (expr = the call).
  for (const char* call : {"slot()", "slot(center: (1, 2))", "slot(size: (3, 4))", "slot((1, 2), (3, 4))",
                           "slot(center: (1, 2), (3, 4))", "slot(center: (1, 2), size: (3, 4), depth: 5)",
                           "slot(center: (1, 2), center: (1, 2), size: (3, 4))", "slot(centre: (1, 2), size: (3, 4))",
                           "slot(center: (1, 2), size: (3, 4), size: (3, 4))", "slot(Center: (1, 2), size: (3, 4))"}) {
    CAD_CHECK(fails(src_of(call), 2, ProfileError::bad_args, 3, 4, 13));
  }
}

CAD_TEST(value_errors) {
  //          1         2         3         4         5
  // 12345678901234567890123456789012345678901234567890
  //     profile slot(center: (50, 30), size: (40, 12))
  const auto slot = [](std::string_view center, std::string_view size) {
    return src_of("slot(center: " + std::string(center) + ", size: " + std::string(size) + ")");
  };
  // Not a pair (expr = the value): the center at column 26, the size after it.
  CAD_CHECK(fails(slot("50", "(40, 12)"), 2, ProfileError::not_pair, 3, 4, 26));
  CAD_CHECK(fails(slot("(50, 30, 0)", "(40, 12)"), 2, ProfileError::not_pair, 3, 4, 26));
  CAD_CHECK(fails(slot("(50, 30)", "40"), 2, ProfileError::not_pair, 3, 4, 42));
  CAD_CHECK(fails(slot("(50, 30)", "f(40, 12)"), 2, ProfileError::not_pair, 3, 4, 42));
  // The center comes first: a bad center wins over a bad size.
  CAD_CHECK(fails(slot("50", "40"), 2, ProfileError::not_pair, 3, 4, 26));
  // Evaluation errors at the component; the first component first.
  CAD_CHECK(fails(slot("(w, 30)", "(40, 12)"), 2, ProfileError::eval, 3, 4, 27, EvalError::unknown_name));
  CAD_CHECK(fails(slot("(50, w)", "(40, 12)"), 2, ProfileError::eval, 3, 4, 31, EvalError::unknown_name));
  // expr is the component even when evaluate stops below it.
  CAD_CHECK(fails(slot("(2 * w, 30)", "(40, 12)"), 2, ProfileError::eval, 3, 4, 27, EvalError::unknown_name));
  CAD_CHECK(fails(slot("(50, 30)", "(40, 1 / 0)"), 2, ProfileError::eval, 3, 4, 47, EvalError::division_by_zero));
  CAD_CHECK(fails(slot("(50, 30)", "(2parsec, 12)"), 2, ProfileError::eval, 3, 4, 43, EvalError::unknown_unit));
  CAD_CHECK(fails(slot("(v, w)", "(40, 12)"), 2, ProfileError::eval, 3, 4, 27, EvalError::unknown_name));
  CAD_CHECK(fails(slot("(50, (1, 2))", "(40, 12)"), 2, ProfileError::eval, 3, 4, 31, EvalError::unsupported));
  // Not lengths.
  CAD_CHECK(fails(slot("(50deg, 30)", "(40, 12)"), 2, ProfileError::not_length, 3, 4, 27));
  CAD_CHECK(fails(slot("(50, 30)", "(40, 2mm * 6mm)"), 2, ProfileError::not_length, 3, 4, 47));
  CAD_CHECK(fails("part p {\n  units mm\n  param a = 1rad\n  op pocket \"a\" {\n    profile slot(center: (50, 30), "
                  "size: (a, 12))\n  }\n}\n",
                  3, ProfileError::not_length, 4, 5, 43));
  // Sizes must be finite and positive; centers only finite.
  CAD_CHECK(fails(slot("(50, 30)", "(0, 12)"), 2, ProfileError::not_positive, 3, 4, 43));
  CAD_CHECK(fails(slot("(50, 30)", "(40, -0)"), 2, ProfileError::not_positive, 3, 4, 47));
  CAD_CHECK(fails(slot("(50, 30)", "(-40, 12)"), 2, ProfileError::not_positive, 3, 4, 43));
  CAD_CHECK(fails(slot("(50, 30)", "(40, 1mm - 2mm)"), 2, ProfileError::not_positive, 3, 4, 47));
  CAD_CHECK(slot_is(slot("(-50, -30)", "(40, 12)"), 2, -50.0, -30.0, 40.0, 12.0, 3));
  // Finite in the file unit, infinite in mm.
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"a\" {\n    profile slot(center: (1e307, 30), size: (40, 12))\n"
                  "  }\n}\n",
                  2, ProfileError::not_finite, 3, 4, 27));
  CAD_CHECK(fails("part p {\n  units ft\n  op pocket \"a\" {\n    profile slot(center: (5, 30), size: (40, 1e307))\n"
                  "  }\n}\n",
                  2, ProfileError::not_positive, 3, 4, 46));
}

CAD_TEST(each_reader_its_own_shape) {
  const std::string slot_src = src_of("slot(center: (50, 30), size: (40, 12))");
  const std::string rect_src = src_of("rect(center: (50, 30), size: (40, 12))");
  const l::SyntaxTree ts = parse(slot_src);
  const l::SyntaxTree tr = parse(rect_src);
  CAD_REQUIRE(!ts.statements.empty() && !tr.statements.empty());
  const auto read = [](const l::SyntaxTree& t, bool slot) {
    const m::ParamsResult p = m::collect_params(t, t.root);
    const std::span<const m::Param> params(p.params.data(), p.params.size());
    return slot ? m::read_slot(t, 2, params, 1.0) : m::read_rect(t, 2, params, 1.0);
  };
  // read_rect on a slot and read_slot on a rect: unknown_shape at the call (line 4, column 13).
  for (const bool slot : {false, true}) {
    const l::SyntaxTree& t = slot ? tr : ts;
    const m::RectResult r = read(t, slot);
    CAD_CHECK(r.error == ProfileError::unknown_shape && r.stmt == 3u);
    CAD_CHECK(r.expr < t.exprs.size() && t.exprs[r.expr].line == 4u && t.exprs[r.expr].column == 13u);
    CAD_CHECK(same(r.size[0], 0.0) && same(r.center[0], 0.0));
  }
  // Each on its own: the same four values.
  const m::RectResult a = read(ts, true);
  const m::RectResult b = read(tr, false);
  CAD_CHECK(a.error == ProfileError::none && b.error == ProfileError::none);
  CAD_CHECK(same(a.center[0], b.center[0]) && same(a.center[1], b.center[1]) && same(a.size[0], b.size[0]) &&
            same(a.size[1], b.size[1]) && a.stmt == b.stmt && same(a.size[1], 12.0));
}

CAD_TEST(read_as_written) {
  // A square and a slot long in v are read as they stand; what a size means is the ring's business.
  CAD_CHECK(slot_is(src_of("slot(center: (5, 6), size: (12, 12))"), 2, 5.0, 6.0, 12.0, 12.0, 3));
  CAD_CHECK(slot_is(src_of("slot(center: (5, 6), size: (12, 40))"), 2, 5.0, 6.0, 12.0, 40.0, 3));
}
