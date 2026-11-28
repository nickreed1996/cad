// sketch_points_test.cpp — acceptance tests for T-371: the points and lines of an `op sketch` block
// (cad/model/sketch_points.hpp: is_line_name, collect_sketch_points; D-050, D-051,
// docs/algorithms/sketch.md).
//
// - points: the name and the drawn position in mm (file unit, own units, parameters, signs), in file
//   order; lines: the two point indices, in file order; every other statement is skipped;
// - a point must be written above the line that uses it;
// - what is refused, with the statement and the expression at fault: a wrong form, a point named like
//   a line, a name used twice, a coordinate that does not evaluate or is not a length, a line to a
//   point that is not there, a line from a point to itself; the first error in file order; nothing is
//   returned on an error.
#include "cad/model/sketch_points.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SketchPointsError;
using m::EvalError;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::SketchPointsResult r;
  bool parsed = false;
};

// A part with `head` at part level (units, params) and one `op sketch` whose block is `body`. The op
// is on the line after the head, its block's first statement on the next.
Read read(std::string_view head, std::string_view body) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n" + std::string(head) + "  op sketch \"s\" {\n" + std::string(body) + "  }\n}\n";
  if (!l::parse_file(l::tokenize(src), out.tree, d) || out.tree.statements.empty()) return out;
  l::StmtId op = 0;
  bool found = false;
  for (const l::StmtId id : out.tree.statements[out.tree.root].body) {
    if (out.tree.statements[id].keyword == "op") {
      op = id;
      found = true;
    }
  }
  if (!found) return out;
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  if (p.error != m::ParamError::none) return out;
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  out.r = m::collect_sketch_points(out.tree, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
  out.parsed = true;
  return out;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool ok(const Read& x, std::size_t points, std::size_t lines) {
  return x.parsed && x.r.error == E::none && x.r.points.size() == points && x.r.lines.size() == lines && x.r.stmt == 0u &&
         x.r.expr == 0u && x.r.eval.error == EvalError::none;
}

// Point i: its name, its position bit for bit, and the line its statement is on.
bool point_is(const Read& x, std::size_t i, std::string_view name, double u, double v, std::uint32_t line) {
  if (i >= x.r.points.size()) return false;
  const m::SketchPoint& p = x.r.points[i];
  return p.name == name && same(p.mm[0], u) && same(p.mm[1], v) && x.tree.statements[p.stmt].keyword == "point" &&
         x.tree.statements[p.stmt].line == line;
}

bool line_is(const Read& x, std::size_t i, std::size_t p, std::size_t q, std::uint32_t line) {
  if (i >= x.r.lines.size()) return false;
  const m::SketchLine& ln = x.r.lines[i];
  return ln.p == p && ln.q == q && x.tree.statements[ln.stmt].keyword == "line" && x.tree.statements[ln.stmt].line == line;
}

// Error e at the statement on `line`, nothing returned; `expr` is the text of the node named ("" for
// expr 0).
bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "", EvalError ee = EvalError::none) {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.points.empty() || !x.r.lines.empty() || x.r.eval.error != ee) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

const char* const kMm = "  units mm\n";  // the op is on line 3, its block starts on line 4

}  // namespace

CAD_TEST(line_names) {
  for (const char* n : {"e1", "e2", "e10", "e007", "e0", "e1234567890"}) CAD_CHECK(m::is_line_name(n));
  for (const char* n : {"", "e", "a", "a1", "e1a", "ea1", "E1", "e_1", "e1_", "ee1", "e-1", "1e", "edge", "e1.5", "e 1", "e/", "e:"})
    CAD_CHECK(!m::is_line_name(n));
}

CAD_TEST(points) {
  {
    const Read x = read(kMm, "    point a(0, 0)\n    point b(38, 1)\n    point corner_3(41.5, 29)\n");
    CAD_REQUIRE(ok(x, 3, 0));
    CAD_CHECK(point_is(x, 0, "a", 0.0, 0.0, 4) && point_is(x, 1, "b", 38.0, 1.0, 5) && point_is(x, 2, "corner_3", 41.5, 29.0, 6));
  }
  {  // signs, the file's unit, a unit of its own, parameters and arithmetic
    const Read x = read("  units in\n  param w = 2\n  param t = 5mm\n",
                        "    point a(-1, 0)\n    point b(10mm, 2)\n    point c(w, -t)\n    point d(2 * w + 1, t / 2)\n");
    CAD_REQUIRE(ok(x, 4, 0));
    CAD_CHECK(point_is(x, 0, "a", -25.4, 0.0, 6) && point_is(x, 1, "b", 10.0, 50.8, 7));
    CAD_CHECK(point_is(x, 2, "c", 50.8, -5.0, 8) && point_is(x, 3, "d", 127.0, 2.5, 9));
  }
  {  // no units statement: the factor the caller passed (1 here); a space before `(` is the same call
    const Read x = read("", "    point a (3, 4)\n");
    CAD_CHECK(ok(x, 1, 0) && point_is(x, 0, "a", 3.0, 4.0, 3));
  }
  // An empty block, and a block with other statements only.
  CAD_CHECK(ok(read(kMm, ""), 0, 0));
  CAD_CHECK(ok(read(kMm, "    fix a\n    horizontal e1\n    distance a b 40\n"), 0, 0));
  // Names that only look like line names are fine.
  CAD_CHECK(ok(read(kMm, "    point e(0, 0)\n    point e1a(1, 0)\n    point edge(2, 0)\n    point E1(3, 0)\n"), 4, 0));
}

CAD_TEST(lines) {
  {
    const Read x = read(kMm, "    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n    line a b\n    line c b\n    line c a\n");
    CAD_REQUIRE(ok(x, 3, 3));
    CAD_CHECK(line_is(x, 0, 0, 1, 7) && line_is(x, 1, 2, 1, 8) && line_is(x, 2, 2, 0, 9));
  }
  {  // Points, lines and constraints mixed: other statements are skipped, order is file order.
    const Read x = read(kMm,
                        "    point a(0, 0)\n    fix a\n    point b(38, 1)\n    line a b\n    horizontal e1\n"
                        "    point c(41, 29)\n    distance a b 40\n    line b c\n    points a(1, 2)\n    lines a a\n");
    CAD_REQUIRE(ok(x, 3, 2));
    CAD_CHECK(point_is(x, 2, "c", 41.0, 29.0, 9) && line_is(x, 0, 0, 1, 7) && line_is(x, 1, 1, 2, 11));
  }
  {  // The same line twice, either way round, is not this reader's business.
    const Read x = read(kMm, "    point a(0, 0)\n    point b(1, 0)\n    line a b\n    line b a\n    line a b\n");
    CAD_CHECK(ok(x, 2, 3) && line_is(x, 1, 1, 0, 7) && line_is(x, 2, 0, 1, 8));
  }
  // Nested blocks are not searched.
  CAD_CHECK(ok(read(kMm, "    point a(0, 0)\n    group {\n      point b(1, 1)\n      line a b\n    }\n"), 1, 0));
}

CAD_TEST(point_errors) {
  // The form: exactly one argument, no value, no block ...
  CAD_CHECK(fails(read(kMm, "    point\n"), E::bad_form, 4));
  CAD_CHECK(fails(read(kMm, "    point a(0, 0) b(1, 1)\n"), E::bad_form, 4));
  CAD_CHECK(fails(read(kMm, "    point a (0, 0) 5\n"), E::bad_form, 4));
  CAD_CHECK(fails(read(kMm, "    point a(0, 0) = 3\n"), E::bad_form, 4));
  CAD_CHECK(fails(read(kMm, "    point = 3\n"), E::bad_form, 4));
  CAD_CHECK(fails(read(kMm, "    point a(0, 0) {\n    }\n"), E::bad_form, 4));
  // ... which is a call of a name with two positional arguments.
  CAD_CHECK(fails(read(kMm, "    point a\n"), E::bad_form, 4, "a"));
  CAD_CHECK(fails(read(kMm, "    point (0, 0)\n"), E::bad_form, 4, "(0, 0)"));
  CAD_CHECK(fails(read(kMm, "    point a(0)\n"), E::bad_form, 4, "a(0)"));
  CAD_CHECK(fails(read(kMm, "    point a()\n"), E::bad_form, 4, "a()"));
  CAD_CHECK(fails(read(kMm, "    point a(0, 0, 0)\n"), E::bad_form, 4, "a(0, 0, 0)"));
  CAD_CHECK(fails(read(kMm, "    point a(u: 0, v: 0)\n"), E::bad_form, 4, "a(u: 0, v: 0)"));
  CAD_CHECK(fails(read(kMm, "    point a(0, v: 0)\n"), E::bad_form, 4, "a(0, v: 0)"));
  CAD_CHECK(fails(read(kMm, "    point a.b(0, 0)\n"), E::bad_form, 4, "a.b(0, 0)"));
  CAD_CHECK(fails(read(kMm, "    point \"a\"\n"), E::bad_form, 4, "\"a\""));
  // A point named like a line; the expression is the name.
  CAD_CHECK(fails(read(kMm, "    point a(0, 0)\n    point e1(1, 1)\n"), E::reserved_name, 5, "e1"));
  CAD_CHECK(fails(read(kMm, "    point e12(1, 1)\n"), E::reserved_name, 4, "e12"));
  // A name used twice: the second one is at fault.
  CAD_CHECK(fails(read(kMm, "    point a(0, 0)\n    point b(1, 1)\n    point a(0, 0)\n"), E::duplicate_point, 6, "a"));
  // A coordinate that does not evaluate: the coordinate, and evaluate's own error.
  CAD_CHECK(fails(read(kMm, "    point a(0, nope)\n"), E::eval, 4, "nope", EvalError::unknown_name));
  CAD_CHECK(fails(read(kMm, "    point a(1 / 0, 2)\n"), E::eval, 4, "1 / 0", EvalError::division_by_zero));
  CAD_CHECK(fails(read(kMm, "    point a(1mm + 2, 2)\n"), E::eval, 4, "1mm + 2", EvalError::dim_mismatch));
  CAD_CHECK(fails(read(kMm, "    point a(1, (2, 3))\n"), E::eval, 4, "(2, 3)", EvalError::unsupported));
  // The first coordinate is read before the second.
  CAD_CHECK(fails(read(kMm, "    point a(nope, 1 / 0)\n"), E::eval, 4, "nope", EvalError::unknown_name));
  // Not a length: an angle, an area; not finite in mm.
  CAD_CHECK(fails(read(kMm, "    point a(30deg, 0)\n"), E::not_length, 4, "30deg"));
  CAD_CHECK(fails(read(kMm, "    point a(0, 2mm * 3mm)\n"), E::not_length, 4, "2mm * 3mm"));
  {  // finite in the file's unit, infinite in mm: the coordinate at column 16
    const Read x = read("  units in\n", "    point a(0, 1e308)\n");
    CAD_CHECK(x.parsed && x.r.error == E::not_length && x.tree.statements[x.r.stmt].line == 4u &&
              x.tree.exprs[x.r.expr].column == 16u && x.r.points.empty());
  }
  // The checks of one point in order: the form, the reserved name, the name used twice, the coordinates.
  CAD_CHECK(fails(read(kMm, "    point e1(nope)\n"), E::bad_form, 4, "e1(nope)"));
  CAD_CHECK(fails(read(kMm, "    point e1(nope, 0)\n"), E::reserved_name, 4, "e1"));
  CAD_CHECK(fails(read(kMm, "    point a(0, 0)\n    point a(nope, 0)\n"), E::duplicate_point, 5, "a"));
}

CAD_TEST(line_errors) {
  const std::string pts = "    point a(0, 0)\n    point b(1, 0)\n";  // lines 4 and 5
  // The form: exactly two arguments, no value, no block, both names.
  CAD_CHECK(fails(read(kMm, pts + "    line\n"), E::bad_form, 6));
  CAD_CHECK(fails(read(kMm, pts + "    line a\n"), E::bad_form, 6));
  CAD_CHECK(fails(read(kMm, pts + "    line a b a\n"), E::bad_form, 6));
  CAD_CHECK(fails(read(kMm, pts + "    line a b = 2\n"), E::bad_form, 6));
  CAD_CHECK(fails(read(kMm, pts + "    line a b {\n    }\n"), E::bad_form, 6));
  CAD_CHECK(fails(read(kMm, pts + "    line a 5\n"), E::bad_form, 6, "5"));
  CAD_CHECK(fails(read(kMm, pts + "    line \"a\" b\n"), E::bad_form, 6, "\"a\""));
  CAD_CHECK(fails(read(kMm, pts + "    line a b.c\n"), E::bad_form, 6, "b.c"));
  // A point that is not there: the name at fault. The first argument is looked up before the second
  // is looked at.
  CAD_CHECK(fails(read(kMm, pts + "    line a c\n"), E::unknown_point, 6, "c"));
  CAD_CHECK(fails(read(kMm, pts + "    line c a\n"), E::unknown_point, 6, "c"));
  CAD_CHECK(fails(read(kMm, pts + "    line c 5\n"), E::unknown_point, 6, "c"));
  CAD_CHECK(fails(read(kMm, pts + "    line A b\n"), E::unknown_point, 6, "A"));
  // A point written below the line is not there yet.
  CAD_CHECK(fails(read(kMm, pts + "    line b c\n    point c(2, 2)\n"), E::unknown_point, 6, "c"));
  // A line's own name is not a point.
  CAD_CHECK(fails(read(kMm, pts + "    line a b\n    line e1 a\n"), E::unknown_point, 7, "e1"));
  // From a point to itself: the second argument.
  CAD_CHECK(fails(read(kMm, pts + "    line b b\n"), E::same_point, 6, "b"));
  {
    const Read x = read(kMm, pts + "    line b b\n");
    CAD_CHECK(x.parsed && x.r.error == E::same_point && x.tree.exprs[x.r.expr].column == 12u);
  }
}

CAD_TEST(first_error_wins) {
  // The first error in file order, whatever comes after, and nothing read before it is returned.
  CAD_CHECK(fails(read(kMm, "    point a(0, 0)\n    point b(1, 0)\n    line a b\n    line a z\n    point a(5, 5)\n"), E::unknown_point, 7,
                  "z"));
  CAD_CHECK(fails(read(kMm, "    point a(0, 0)\n    point a(1, 0)\n    line q q\n"), E::duplicate_point, 5, "a"));
  CAD_CHECK(fails(read(kMm, "    line a b\n    point a(0, 0)\n    point b(1, 0)\n"), E::unknown_point, 4, "a"));
}
