// op_point_test.cpp — acceptance tests for T-315: op_point in cad/model/op_point.hpp, the reader of
// an op statement whose argument is a point, `<keyword> (u, v)`.
//
// - the two coordinates in mm: plain numbers in the file's unit, numbers with a unit of their own,
//   parameters and expressions, negative and zero coordinates, any keyword, anywhere in the block;
// - nested blocks are not searched;
// - errors with the statement, and the coordinate that is wrong: missing, duplicate, the forms that
//   are not one pair, evaluation errors, not a length, not finite in mm; the first coordinate is
//   read before the second; mm is {0, 0} on every error.
#include "cad/model/op_point.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::ArgError;
using m::EvalError;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::PointArg r;
  l::StmtId op = 0;
  bool parsed = false;
};

// A part with `head` at part level (units, params) and one op whose block is `body`; op_point on
// that op for `keyword`.
Read read(std::string_view head, std::string_view body, std::string_view keyword) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n" + std::string(head) + "  op slot \"s\" {\n" + std::string(body) + "  }\n}\n";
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
  out.r = m::op_point(out.tree, out.op, keyword, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
  out.parsed = true;
  return out;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

// Success: the two coordinates bit for bit, at the keyword's statement on `line`, expr 0.
bool is(const Read& x, double u, double v, std::string_view keyword, std::uint32_t line) {
  return x.parsed && x.r.error == ArgError::none && same(x.r.mm[0], u) && same(x.r.mm[1], v) &&
         x.tree.statements[x.r.stmt].keyword == keyword && x.tree.statements[x.r.stmt].line == line && x.r.expr == 0u &&
         x.r.eval.error == EvalError::none;
}

// Failure e at the statement on `line` with mm {0, 0}; `expr` is the text of the node named ("" for none).
bool fails(const Read& x, ArgError e, std::uint32_t line, std::string_view expr = "", EvalError ee = EvalError::none) {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!same(x.r.mm[0], 0.0) || !same(x.r.mm[1], 0.0) || x.r.eval.error != ee) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

const char* const kMm = "  units mm\n";  // the op is on line 3, its block starts on line 4

}  // namespace

CAD_TEST(the_two_coordinates) {
  CAD_CHECK(is(read(kMm, "    start (30, 12.5)\n", "start"), 30.0, 12.5, "start", 4));
  // any keyword, anywhere in the block
  CAD_CHECK(is(read(kMm, "    setup top\n    start (1, 2)\n    end (70, 30)\n    width 6\n", "end"), 70.0, 30.0, "end", 6));
  CAD_CHECK(is(read(kMm, "    setup top\n    start (1, 2)\n    end (70, 30)\n    width 6\n", "start"), 1.0, 2.0, "start", 5));
  CAD_CHECK(is(read(kMm, "    at (3, 4)\n", "at"), 3.0, 4.0, "at", 4));
  // negative, zero, the order as written
  CAD_CHECK(is(read(kMm, "    start (-5, 0)\n", "start"), -5.0, 0.0, "start", 4));
  CAD_CHECK(is(read(kMm, "    start (0, -7.25)\n", "start"), 0.0, -7.25, "start", 4));
  // the file's unit for a plain number, a unit of its own on either coordinate
  CAD_CHECK(is(read("  units in\n", "    start (1, 2)\n", "start"), 25.4, 50.8, "start", 4));
  CAD_CHECK(is(read("  units in\n", "    start (10mm, 2)\n", "start"), 10.0, 50.8, "start", 4));
  CAD_CHECK(is(read(kMm, "    start (1in, 2cm)\n", "start"), 25.4, 20.0, "start", 4));
  // no units statement: the factor the caller passed (1 here)
  CAD_CHECK(is(read("", "    start (3, 4)\n", "start"), 3.0, 4.0, "start", 3));
  // parameters and expressions
  CAD_CHECK(is(read("  units mm\n  param w = 40\n  param h = 12mm\n", "    start (w / 2, h + 1mm)\n", "start"), 20.0, 13.0, "start", 6));
  CAD_CHECK(is(read(kMm, "    start (2 * 3 + 1, -(4 - 1))\n", "start"), 7.0, -3.0, "start", 4));
}

CAD_TEST(nested_blocks_are_not_searched) {
  CAD_CHECK(fails(read(kMm, "    path {\n      start (1, 2)\n    }\n", "start"), ArgError::missing, 3));
  CAD_CHECK(is(read(kMm, "    path {\n      start (1, 2)\n    }\n    start (8, 9)\n", "start"), 8.0, 9.0, "start", 7));
}

CAD_TEST(missing_and_duplicate) {
  // missing: at the op
  CAD_CHECK(fails(read(kMm, "    end (1, 2)\n", "start"), ArgError::missing, 3));
  CAD_CHECK(fails(read(kMm, "", "start"), ArgError::missing, 3));
  // the keyword is compared exactly
  CAD_CHECK(fails(read(kMm, "    Start (1, 2)\n    starts (1, 2)\n", "start"), ArgError::missing, 3));
  // duplicate: at the second, whatever either looks like
  CAD_CHECK(fails(read(kMm, "    start (1, 2)\n    end (3, 4)\n    start (5, 6)\n", "start"), ArgError::duplicate, 6));
  CAD_CHECK(fails(read(kMm, "    start 1\n    start (5, 6)\n", "start"), ArgError::duplicate, 5));
}

CAD_TEST(not_one_pair) {
  for (const char* body : {"    start\n", "    start 3\n", "    start (1, 2) (3, 4)\n", "    start (1, 2, 3)\n", "    start (5)\n",
                           "    start [1, 2]\n", "    start = (1, 2)\n", "    start (1, 2) {\n    }\n", "    start p(1, 2)\n",
                           "    start 1 2\n"}) {
    CAD_CHECK(fails(read(kMm, body, "start"), ArgError::bad_form, 4));
  }
}

CAD_TEST(a_coordinate_that_is_wrong) {
  // evaluation errors: the coordinate, and evaluate's own error
  CAD_CHECK(fails(read(kMm, "    start (nope, 2)\n", "start"), ArgError::eval, 4, "nope", EvalError::unknown_name));
  CAD_CHECK(fails(read(kMm, "    start (1, nope + 1)\n", "start"), ArgError::eval, 4, "nope + 1", EvalError::unknown_name));
  CAD_CHECK(fails(read(kMm, "    start (1, 1mm + 2)\n", "start"), ArgError::eval, 4, "1mm + 2", EvalError::dim_mismatch));
  // not a length
  CAD_CHECK(fails(read(kMm, "    start (45deg, 2)\n", "start"), ArgError::not_length, 4, "45deg"));
  CAD_CHECK(fails(read(kMm, "    start (1, 2mm * 3mm)\n", "start"), ArgError::not_length, 4, "2mm * 3mm"));
  // finite in the file's unit, infinite in mm
  {
    const Read a = read("  units in\n", "    start (1e308, 2)\n", "start");
    CAD_CHECK(a.parsed && a.r.error == ArgError::not_length && a.tree.statements[a.r.stmt].line == 4u &&
              a.tree.exprs[a.r.expr].column == 12u && same(a.r.mm[0], 0.0) && same(a.r.mm[1], 0.0));
    const Read b = read("  units in\n", "    start (1, -1e308)\n", "start");
    CAD_CHECK(b.parsed && b.r.error == ArgError::not_length && b.tree.exprs[b.r.expr].column == 15u &&
              same(b.r.mm[0], 0.0) && same(b.r.mm[1], 0.0));
  }
  CAD_CHECK(is(read(kMm, "    start (1e308, -1e308)\n", "start"), 1e308, -1e308, "start", 4));
  // the first coordinate is read before the second
  CAD_CHECK(fails(read(kMm, "    start (45deg, nope)\n", "start"), ArgError::not_length, 4, "45deg"));
  CAD_CHECK(fails(read(kMm, "    start (nope, 45deg)\n", "start"), ArgError::eval, 4, "nope", EvalError::unknown_name));
  // the form is judged before any coordinate
  CAD_CHECK(fails(read(kMm, "    start (nope, 2, 3)\n", "start"), ArgError::bad_form, 4));
  // a good first coordinate is not kept when the second fails
  CAD_CHECK(fails(read(kMm, "    start (7, 45deg)\n", "start"), ArgError::not_length, 4, "45deg"));
}
