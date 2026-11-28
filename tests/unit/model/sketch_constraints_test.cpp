// sketch_constraints_test.cpp — acceptance tests for T-372: the constraints of an `op sketch` block
// (cad/model/sketch_constraints.hpp: sketch_line_index, collect_sketch_constraints; D-050, D-051,
// docs/algorithms/sketch.md).
//
// - the line a line name stands for;
// - each statement to its constraint: fix, coincident, horizontal, vertical and distance, with two
//   points or (the last three) one line; lengths in mm; file order; `point`, `line` and `was` skipped;
// - what is refused, with the statement and the expression at fault: an unknown statement, a wrong
//   form, a point or a line that is not there, the same point twice, a length that does not
//   evaluate, is not a length or is not positive; the first error in file order; nothing is returned
//   on an error.
#include "cad/model/sketch_constraints.hpp"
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
#include "cad/model/sketch_points.hpp"
#include "cad/model/units.hpp"
#include "cad/sketch/constraints.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SketchConstraintsError;
using K = cad::sketch::ConstraintKind;
using m::EvalError;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::SketchConstraintsResult r;
  bool parsed = false;
};

// Four points and three lines, on lines 4 to 10 of the file when the head is one line:
//   a (0, 0), b (38, 1), c (41, 29), d (-2.5, 30);  e1 = a b, e2 = c b, e3 = d c.
const char* const kGeometry =
    "    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n    point d(-2.5, 30)\n"
    "    line a b\n    line c b\n    line d c\n";
const char* const kMm = "  units mm\n";  // then the op is on line 3 and `body` starts on line 11

// A part with `head` at part level and one `op sketch` whose block is kGeometry then `body`. The
// points and lines are read by collect_sketch_points; then the constraints.
Read read(std::string_view head, std::string_view body) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src =
      "part \"p\" {\n" + std::string(head) + "  op sketch \"s\" {\n" + kGeometry + std::string(body) + "  }\n}\n";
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
  const std::span<const m::Param> params(p.params.data(), p.params.size());
  const m::SketchPointsResult g = m::collect_sketch_points(out.tree, op, params, factor);
  if (g.error != m::SketchPointsError::none || g.points.size() < 4u || g.lines.size() < 3u) return out;
  // Only the four points and three lines of kGeometry are passed on, whatever `body` adds.
  out.r = m::collect_sketch_constraints(out.tree, op, std::span<const m::SketchPoint>(g.points.data(), 4),
                                        std::span<const m::SketchLine>(g.lines.data(), 3), params, factor);
  out.parsed = true;
  return out;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool ok(const Read& x, std::size_t count) {
  return x.parsed && x.r.error == E::none && x.r.constraints.size() == count && x.r.stmts.size() == count &&
         x.r.stmt == 0u && x.r.expr == 0u && x.r.eval.error == EvalError::none;
}

// Constraint i: every field bit for bit, and the keyword and line of its statement.
bool is(const Read& x, std::size_t i, K kind, std::uint32_t p, std::uint32_t q, double a, double b,
        std::string_view keyword, std::uint32_t line) {
  if (i >= x.r.constraints.size() || i >= x.r.stmts.size()) return false;
  const cad::sketch::Constraint& c = x.r.constraints[i];
  const l::Statement& s = x.tree.statements[x.r.stmts[i]];
  return c.kind == kind && c.p == p && c.q == q && same(c.a, a) && same(c.b, b) && s.keyword == keyword && s.line == line;
}

// Error e at the statement on `line`, nothing returned; `expr` is the text of the node named ("" for
// expr 0), `column` its column when not 0.
bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "", std::uint32_t column = 0,
           EvalError ee = EvalError::none) {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.constraints.empty() || !x.r.stmts.empty() || x.r.eval.error != ee) return false;
  if (expr.empty()) return x.r.expr == 0u;
  if (x.r.expr == 0u || l::format_expr(x.tree.exprs, x.r.expr) != expr) return false;
  return column == 0u || x.tree.exprs[x.r.expr].column == column;
}

}  // namespace

CAD_TEST(line_index) {
  CAD_CHECK(m::sketch_line_index("e1", 3) == 0u && m::sketch_line_index("e2", 3) == 1u && m::sketch_line_index("e3", 3) == 2u);
  // No such line: the count comes back.
  CAD_CHECK(m::sketch_line_index("e4", 3) == 3u && m::sketch_line_index("e0", 3) == 3u && m::sketch_line_index("e1", 0) == 0u);
  CAD_CHECK(m::sketch_line_index("e30", 3) == 3u && m::sketch_line_index("e13", 3) == 3u && m::sketch_line_index("e31", 3) == 3u);
  // Leading zeros are digits like any other.
  CAD_CHECK(m::sketch_line_index("e03", 3) == 2u && m::sketch_line_index("e003", 5) == 2u && m::sketch_line_index("e00", 3) == 3u);
  // More than one digit.
  CAD_CHECK(m::sketch_line_index("e10", 12) == 9u && m::sketch_line_index("e12", 12) == 11u && m::sketch_line_index("e13", 12) == 12u);
  CAD_CHECK(m::sketch_line_index("e120", 200) == 119u && m::sketch_line_index("e21", 12) == 12u);
  // A number too large for any integer type is just a line that is not there.
  CAD_CHECK(m::sketch_line_index("e99999999999999999999999999999999999999", 7) == 7u);
  CAD_CHECK(m::sketch_line_index("e18446744073709551617", 5) == 5u);
  // Not a line name at all.
  for (const char* n : {"", "e", "a", "a1", "e1a", "E1", "1", "e-1", "e1.0"}) CAD_CHECK(m::sketch_line_index(n, 3) == 3u);
}

CAD_TEST(each_statement) {
  {  // fix: the point stays where it was drawn; q is 0.
    const Read x = read(kMm, "    fix a\n    fix d\n    fix c\n");
    CAD_REQUIRE(ok(x, 3));
    CAD_CHECK(is(x, 0, K::fixed, 0, 0, 0.0, 0.0, "fix", 11) && is(x, 1, K::fixed, 3, 0, -2.5, 30.0, "fix", 12));
    CAD_CHECK(is(x, 2, K::fixed, 2, 0, 41.0, 29.0, "fix", 13));
  }
  {  // coincident: two points, in the order written.
    const Read x = read(kMm, "    coincident a c\n    coincident d b\n");
    CAD_REQUIRE(ok(x, 2));
    CAD_CHECK(is(x, 0, K::coincident, 0, 2, 0.0, 0.0, "coincident", 11) && is(x, 1, K::coincident, 3, 1, 0.0, 0.0, "coincident", 12));
  }
  {  // horizontal and vertical: two points, or a line, whose points come in the line's own order.
    const Read x = read(kMm, "    horizontal a b\n    horizontal e2\n    vertical d a\n    vertical e3\n    vertical e1\n");
    CAD_REQUIRE(ok(x, 5));
    CAD_CHECK(is(x, 0, K::horizontal, 0, 1, 0.0, 0.0, "horizontal", 11) && is(x, 1, K::horizontal, 2, 1, 0.0, 0.0, "horizontal", 12));
    CAD_CHECK(is(x, 2, K::vertical, 3, 0, 0.0, 0.0, "vertical", 13) && is(x, 3, K::vertical, 3, 2, 0.0, 0.0, "vertical", 14));
    CAD_CHECK(is(x, 4, K::vertical, 0, 1, 0.0, 0.0, "vertical", 15));
  }
  {  // distance: two points or a line, then the length.
    const Read x = read(kMm, "    distance a b 40\n    distance e2 30\n    distance d a 0.5\n    distance e03 12.25\n");
    CAD_REQUIRE(ok(x, 4));
    CAD_CHECK(is(x, 0, K::distance, 0, 1, 40.0, 0.0, "distance", 11) && is(x, 1, K::distance, 2, 1, 30.0, 0.0, "distance", 12));
    CAD_CHECK(is(x, 2, K::distance, 3, 0, 0.5, 0.0, "distance", 13) && is(x, 3, K::distance, 3, 2, 12.25, 0.0, "distance", 14));
  }
  {  // The length: the file's unit, a unit of its own, parameters and arithmetic. Drawn positions of a
     // fixed point are already mm.
    const Read x = read("  units in\n  param w = 2\n  param t = 5mm\n",
                        "    distance a b 2\n    distance e1 10mm\n    distance e1 w\n    distance a c 2 * t + 1mm\n    fix b\n");
    CAD_REQUIRE(ok(x, 5));
    CAD_CHECK(is(x, 0, K::distance, 0, 1, 50.8, 0.0, "distance", 13) && is(x, 1, K::distance, 0, 1, 10.0, 0.0, "distance", 14));
    CAD_CHECK(is(x, 2, K::distance, 0, 1, 50.8, 0.0, "distance", 15) && is(x, 3, K::distance, 0, 2, 11.0, 0.0, "distance", 16));
    CAD_CHECK(is(x, 4, K::fixed, 1, 0, 38.0 * 25.4, 25.4, "fix", 17));
  }
}

CAD_TEST(order_and_skipped) {
  // No constraints at all.
  CAD_CHECK(ok(read(kMm, ""), 0));
  {  // File order; more points and lines below, and the rename record `was`, are skipped.
    const Read x = read(kMm, "    was \"old\"\n    vertical e2\n    point z(1, 1)\n    fix a\n    line a c\n    distance e1 40\n");
    CAD_REQUIRE(ok(x, 3));
    CAD_CHECK(is(x, 0, K::vertical, 2, 1, 0.0, 0.0, "vertical", 12) && is(x, 1, K::fixed, 0, 0, 0.0, 0.0, "fix", 14));
    CAD_CHECK(is(x, 2, K::distance, 0, 1, 40.0, 0.0, "distance", 16));
  }
  {  // The same constraint twice is kept twice (the solver handles redundant constraints).
    const Read x = read(kMm, "    horizontal e1\n    horizontal a b\n    horizontal e1\n");
    CAD_CHECK(ok(x, 3) && is(x, 2, K::horizontal, 0, 1, 0.0, 0.0, "horizontal", 13));
  }
  // The points and lines given are the ones used, not the block's statements: the helper passes in
  // four points and three lines, so a fifth point and a fourth line written in the block are unknown.
  CAD_CHECK(fails(read(kMm, "    fix a\n    point z(1, 1)\n    fix z\n"), E::unknown_point, 13, "z"));
  CAD_CHECK(fails(read(kMm, "    line a c\n    horizontal e4\n"), E::unknown_line, 12, "e4"));
}

CAD_TEST(unknown_statement) {
  CAD_CHECK(fails(read(kMm, "    fix a\n    parallel e1 e3\n"), E::unknown_statement, 12));
  CAD_CHECK(fails(read(kMm, "    setup top\n"), E::unknown_statement, 11));
  CAD_CHECK(fails(read(kMm, "    depth 5\n"), E::unknown_statement, 11));
  CAD_CHECK(fails(read(kMm, "    Fix a\n"), E::unknown_statement, 11));
  CAD_CHECK(fails(read(kMm, "    fixed a\n"), E::unknown_statement, 11));
  CAD_CHECK(fails(read(kMm, "    points a\n"), E::unknown_statement, 11));
  CAD_CHECK(fails(read(kMm, "    group {\n      fix a\n    }\n"), E::unknown_statement, 11));
}

CAD_TEST(bad_form) {
  // A value or a block.
  CAD_CHECK(fails(read(kMm, "    fix a = 2\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    fix a {\n    }\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    distance a b = 40\n"), E::bad_form, 11));
  // The number of arguments. fix: 1. coincident: 2. horizontal, vertical: 1 or 2. distance: 2 or 3.
  CAD_CHECK(fails(read(kMm, "    fix\n"), E::bad_form, 11) && fails(read(kMm, "    fix a b\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    coincident a\n"), E::bad_form, 11) && fails(read(kMm, "    coincident a b c\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    coincident\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    horizontal\n"), E::bad_form, 11) && fails(read(kMm, "    horizontal a b c\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    vertical\n"), E::bad_form, 11) && fails(read(kMm, "    vertical e1 e2 e3\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    distance\n"), E::bad_form, 11) && fails(read(kMm, "    distance 40\n"), E::bad_form, 11));
  CAD_CHECK(fails(read(kMm, "    distance a b c 40\n"), E::bad_form, 11));
  // Where a point is needed: not a name, or a line's name.
  CAD_CHECK(fails(read(kMm, "    fix 5\n"), E::bad_form, 11, "5"));
  CAD_CHECK(fails(read(kMm, "    fix \"a\"\n"), E::bad_form, 11, "\"a\""));
  CAD_CHECK(fails(read(kMm, "    fix a.b\n"), E::bad_form, 11, "a.b"));
  CAD_CHECK(fails(read(kMm, "    fix e1\n"), E::bad_form, 11, "e1"));
  CAD_CHECK(fails(read(kMm, "    fix e9\n"), E::bad_form, 11, "e9"));
  CAD_CHECK(fails(read(kMm, "    coincident e1 e2\n"), E::bad_form, 11, "e1"));
  CAD_CHECK(fails(read(kMm, "    coincident a e2\n"), E::bad_form, 11, "e2"));
  CAD_CHECK(fails(read(kMm, "    horizontal a e2\n"), E::bad_form, 11, "e2"));
  CAD_CHECK(fails(read(kMm, "    horizontal e1 b\n"), E::bad_form, 11, "e1"));
  CAD_CHECK(fails(read(kMm, "    vertical a 5\n"), E::bad_form, 11, "5"));
  CAD_CHECK(fails(read(kMm, "    distance a e1 40\n"), E::bad_form, 11, "e1"));
  CAD_CHECK(fails(read(kMm, "    distance (1, 2) b 40\n"), E::bad_form, 11, "(1, 2)"));
  // Where one line is needed: not a name, or a name that is not a line's (one point is not enough).
  CAD_CHECK(fails(read(kMm, "    horizontal a\n"), E::bad_form, 11, "a"));
  CAD_CHECK(fails(read(kMm, "    vertical 5\n"), E::bad_form, 11, "5"));
  CAD_CHECK(fails(read(kMm, "    vertical zz\n"), E::bad_form, 11, "zz"));
  CAD_CHECK(fails(read(kMm, "    distance a 40\n"), E::bad_form, 11, "a"));
  CAD_CHECK(fails(read(kMm, "    distance 40 e1\n"), E::bad_form, 11, "40"));
  // D-051: a length that starts with a sign joins the name before it — `a b -3` is `a (b - 3)`, two
  // arguments, and the first is not a line.
  CAD_CHECK(fails(read(kMm, "    distance a b -3\n"), E::bad_form, 11, "a"));
}

CAD_TEST(unknown_names) {
  CAD_CHECK(fails(read(kMm, "    fix z\n"), E::unknown_point, 11, "z"));
  CAD_CHECK(fails(read(kMm, "    fix A\n"), E::unknown_point, 11, "A"));
  CAD_CHECK(fails(read(kMm, "    coincident a z\n"), E::unknown_point, 11, "z"));
  CAD_CHECK(fails(read(kMm, "    coincident z a\n"), E::unknown_point, 11, "z"));
  CAD_CHECK(fails(read(kMm, "    horizontal y z\n"), E::unknown_point, 11, "y"));
  CAD_CHECK(fails(read(kMm, "    distance a z 40\n"), E::unknown_point, 11, "z"));
  // The first point is done completely before the second is looked at.
  CAD_CHECK(fails(read(kMm, "    coincident z 5\n"), E::unknown_point, 11, "z"));
  CAD_CHECK(fails(read(kMm, "    coincident 5 z\n"), E::bad_form, 11, "5"));
  // A line that is not there: three lines are e1, e2, e3.
  CAD_CHECK(fails(read(kMm, "    horizontal e4\n"), E::unknown_line, 11, "e4"));
  CAD_CHECK(fails(read(kMm, "    vertical e0\n"), E::unknown_line, 11, "e0"));
  CAD_CHECK(fails(read(kMm, "    distance e12 40\n"), E::unknown_line, 11, "e12"));
  CAD_CHECK(fails(read(kMm, "    distance e31 40\n"), E::unknown_line, 11, "e31"));
  // The same point twice: the second one is named.
  CAD_CHECK(fails(read(kMm, "    coincident b b\n"), E::same_point, 11, "b", 18));
  CAD_CHECK(fails(read(kMm, "    horizontal c c\n"), E::same_point, 11, "c", 18));
  CAD_CHECK(fails(read(kMm, "    vertical a a\n"), E::same_point, 11, "a", 16));
  CAD_CHECK(fails(read(kMm, "    distance d d 40\n"), E::same_point, 11, "d", 16));
}

CAD_TEST(length_errors) {
  CAD_CHECK(fails(read(kMm, "    distance a b nope\n"), E::eval, 11, "nope", 0, EvalError::unknown_name));
  CAD_CHECK(fails(read(kMm, "    distance e1 1 / 0\n"), E::eval, 11, "1 / 0", 0, EvalError::division_by_zero));
  CAD_CHECK(fails(read(kMm, "    distance e1 \"long\"\n"), E::eval, 11, "\"long\"", 0, EvalError::unsupported));
  CAD_CHECK(fails(read(kMm, "    distance a b 30deg\n"), E::not_length, 11, "30deg"));
  CAD_CHECK(fails(read(kMm, "    distance e1 2mm * 3mm\n"), E::not_length, 11, "2mm * 3mm"));
  CAD_CHECK(fails(read(kMm, "    distance a b 0\n"), E::not_positive, 11, "0"));
  CAD_CHECK(fails(read(kMm, "    distance e1 0mm\n"), E::not_positive, 11, "0mm"));
  CAD_CHECK(fails(read(kMm, "    distance e1 2 - 5\n"), E::not_positive, 11, "2 - 5"));
  CAD_CHECK(fails(read("  units mm\n  param w = 3\n", "    distance e1 0 - w\n"), E::not_positive, 12, "0 - w"));
  {  // finite in the file's unit, infinite in mm
    const Read x = read("  units in\n", "    distance e1 1e308\n");
    CAD_CHECK(x.parsed && x.r.error == E::not_positive && x.tree.statements[x.r.stmt].line == 11u &&
              x.tree.exprs[x.r.expr].column == 17u && x.r.constraints.empty());
  }
  // The names are checked before the length.
  CAD_CHECK(fails(read(kMm, "    distance a z nope\n"), E::unknown_point, 11, "z"));
  CAD_CHECK(fails(read(kMm, "    distance e9 nope\n"), E::unknown_line, 11, "e9"));
  CAD_CHECK(fails(read(kMm, "    distance b b 0\n"), E::same_point, 11, "b"));
}

CAD_TEST(first_error_wins) {
  CAD_CHECK(fails(read(kMm, "    fix a\n    horizontal e1\n    distance e1 0\n    fix z\n    nonsense\n"), E::not_positive, 13, "0"));
  CAD_CHECK(fails(read(kMm, "    fix a\n    nonsense\n    fix z\n"), E::unknown_statement, 12));
  CAD_CHECK(fails(read(kMm, "    fix z\n    nonsense\n"), E::unknown_point, 11, "z"));
}
