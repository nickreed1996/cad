// params_test.cpp — acceptance tests for T-107: collect_params in cad/model/params.hpp.
//
// - parameters of a block in file order, each evaluated with the ones before it (units, dimensions);
// - other statements and parameters inside nested blocks are not collected; a nested block can be
//   asked for its own;
// - errors, with the statement: bad form (no value, no name, two names, not a plain name, a block),
//   duplicates, evaluation errors with evaluate's error and node (forward and self references, unknown
//   units, dimension mismatch); the first error in file order wins and the list is empty on error.
#include "cad/model/params.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::Dim;
using m::EvalError;
using m::ParamError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool has(const m::ParamsResult& r, std::size_t i, std::string_view name, double value, Dim dim) {
  return i < r.params.size() && r.params[i].name == name && same(r.params[i].q.value, value) &&
         r.params[i].q.dim == dim;
}

bool fails(std::string_view src, ParamError e, l::StmtId stmt, EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::ParamsResult r = m::collect_params(t, t.root);
  return r.error == e && r.stmt == stmt && r.eval.error == ee && r.params.empty();
}

constexpr Dim kLen{1, 0};
constexpr Dim kAng{0, 1};
constexpr Dim kNum{0, 0};

}  // namespace

CAD_TEST(params_in_order) {
  const l::SyntaxTree t = parse(
      "part p {\n"
      "  units mm\n"
      "  param wall = 2mm\n"
      "  depth 8\n"
      "  param slot = wall * 3 + 1in\n"
      "  param ratio = slot / wall\n"
      "  param tilt = 30deg\n"
      "  param n = 4\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::ParamsResult r = m::collect_params(t, t.root);
  CAD_REQUIRE(r.error == ParamError::none);
  CAD_REQUIRE(r.params.size() == 5u);
  CAD_CHECK(has(r, 0, "wall", 2.0, kLen));
  CAD_CHECK(has(r, 1, "slot", 2.0 * 3.0 + 25.4, kLen));
  CAD_CHECK(has(r, 2, "ratio", (2.0 * 3.0 + 25.4) / 2.0, kNum));
  CAD_CHECK(has(r, 3, "tilt", 30.0 * 0.017453292519943295, kAng));
  CAD_CHECK(has(r, 4, "n", 4.0, kNum));
  CAD_CHECK(r.stmt == 0u && r.eval.error == EvalError::none);
  // No parameters.
  const l::SyntaxTree e = parse("part p { depth 8 }");
  const m::ParamsResult re = m::collect_params(e, e.root);
  CAD_CHECK(re.error == ParamError::none && re.params.empty());
}

CAD_TEST(only_the_given_block) {
  const l::SyntaxTree t = parse(
      "part p {\n"
      "  param a = 1\n"
      "  op pocket \"x\" {\n"
      "    param b = 2\n"
      "    param a = 3\n"
      "  }\n"
      "  param c = a + 1\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::ParamsResult r = m::collect_params(t, t.root);
  CAD_REQUIRE(r.error == ParamError::none && r.params.size() == 2u);
  CAD_CHECK(has(r, 0, "a", 1.0, kNum) && has(r, 1, "c", 2.0, kNum));
  // The op's own block: its parameters, which do not see the part's.
  const m::ParamsResult inner = m::collect_params(t, 2);
  CAD_REQUIRE(inner.error == ParamError::none && inner.params.size() == 2u);
  CAD_CHECK(has(inner, 0, "b", 2.0, kNum) && has(inner, 1, "a", 3.0, kNum));
  // Other statements are not parameters, even with a value.
  const l::SyntaxTree o = parse("part p { x = 3; size w = 2; param a = 1 }");
  CAD_REQUIRE(!o.statements.empty());
  const m::ParamsResult ro = m::collect_params(o, o.root);
  CAD_CHECK(ro.error == ParamError::none && ro.params.size() == 1u && has(ro, 0, "a", 1.0, kNum));
  // A statement with no block has no parameters.
  const m::ParamsResult none = m::collect_params(t, 1);
  CAD_CHECK(none.error == ParamError::none && none.params.empty());
}

CAD_TEST(bad_form) {
  CAD_CHECK(fails("part p { param a }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param = 3 }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param a b = 1 }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param 3 = 1 }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param \"a\" = 1 }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param a.b = 1 }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param a[1] = 1 }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param a = 1 { } }", ParamError::bad_form, 1));
  CAD_CHECK(fails("part p { param a = 1; depth 2; param b }", ParamError::bad_form, 3));
}

CAD_TEST(duplicates) {
  CAD_CHECK(fails("part p { param a = 1; param b = 2; param a = 3 }", ParamError::duplicate, 3));
  // A duplicate is reported before its value is evaluated.
  CAD_CHECK(fails("part p { param a = 1; param a = zz }", ParamError::duplicate, 2));
}

CAD_TEST(evaluation_errors) {
  // Forward and self references are unknown names: only earlier parameters are visible.
  const l::SyntaxTree t = parse("part p { param a = b + 1; param b = 2 }");
  CAD_REQUIRE(!t.statements.empty());
  const m::ParamsResult r = m::collect_params(t, t.root);
  CAD_CHECK(r.error == ParamError::eval && r.stmt == 1u && r.eval.error == EvalError::unknown_name);
  CAD_CHECK(t.exprs[r.eval.at].kind == l::ExprKind::Name && t.exprs[r.eval.at].text == "b");
  CAD_CHECK(fails("part p { param a = a }", ParamError::eval, 1, EvalError::unknown_name));
  CAD_CHECK(fails("part p { param a = 2xx }", ParamError::eval, 1, EvalError::unknown_unit));
  CAD_CHECK(fails("part p { param a = 1mm; param b = a + 1deg }", ParamError::eval, 2, EvalError::dim_mismatch));
  CAD_CHECK(fails("part p { param a = 0; param b = 1 / a }", ParamError::eval, 2, EvalError::division_by_zero));
  CAD_CHECK(fails("part p { param a = \"text\" }", ParamError::eval, 1, EvalError::unsupported));
  CAD_CHECK(fails("part p { param a = f(1) }", ParamError::eval, 1, EvalError::unsupported));
  // The first error in file order wins.
  CAD_CHECK(fails("part p { param a = 1mm + 1deg; param }", ParamError::eval, 1, EvalError::dim_mismatch));
  CAD_CHECK(fails("part p { param; param a = 1mm + 1deg }", ParamError::bad_form, 1));
}
