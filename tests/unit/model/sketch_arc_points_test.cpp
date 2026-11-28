// sketch_arc_points_test.cpp — acceptance tests for T-386: collect_sketch_points reads
// `arc <from> <to> <center>` (cad/model/sketch_points.hpp; D-055, docs/algorithms/sketch.md).
//
// - an arc goes into `lines` with arc = true, p = from, q = to, c = center; a line has arc = false and
//   c = 0; lines and arcs share one numbering in file order;
// - what is refused, with the statement and the expression at fault: a wrong form, a name that is no
//   point written above, two of the three points the same; the first error in file order; nothing is
//   returned on an error.
#include "cad/model/sketch_points.hpp"
#include "cad_test.hpp"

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

namespace {

struct Read {
  l::SyntaxTree tree;
  m::SketchPointsResult r;
  bool parsed = false;
};

// A part with `units mm` and one `op sketch` whose block is `body`: the op is on line 3, the block's
// first statement on line 4.
Read read(std::string_view body) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n  op sketch \"s\" {\n" + std::string(body) + "  }\n}\n";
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
  if (p.error != m::ParamError::none) return out;
  out.r = m::collect_sketch_points(out.tree, op, std::span<const m::Param>(p.params.data(), p.params.size()), 1.0);
  out.parsed = true;
  return out;
}

bool ok(const Read& x, std::size_t points, std::size_t lines) {
  return x.parsed && x.r.error == E::none && x.r.points.size() == points && x.r.lines.size() == lines && x.r.stmt == 0u &&
         x.r.expr == 0u;
}

// Element i is a line from p to q on source line `line`.
bool line_is(const Read& x, std::size_t i, std::size_t p, std::size_t q, std::uint32_t line) {
  if (i >= x.r.lines.size()) return false;
  const m::SketchLine& e = x.r.lines[i];
  return !e.arc && e.c == 0u && e.p == p && e.q == q && x.tree.statements[e.stmt].keyword == "line" &&
         x.tree.statements[e.stmt].line == line;
}

// Element i is an arc from p to q about c on source line `line`.
bool arc_is(const Read& x, std::size_t i, std::size_t p, std::size_t q, std::size_t c, std::uint32_t line) {
  if (i >= x.r.lines.size()) return false;
  const m::SketchLine& e = x.r.lines[i];
  return e.arc && e.p == p && e.q == q && e.c == c && x.tree.statements[e.stmt].keyword == "arc" &&
         x.tree.statements[e.stmt].line == line;
}

bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "") {
  if (!x.parsed || x.r.error != e || x.tree.statements[x.r.stmt].line != line) return false;
  if (!x.r.points.empty() || !x.r.lines.empty()) return false;
  if (expr.empty()) return x.r.expr == 0u;
  return x.r.expr != 0u && l::format_expr(x.tree.exprs, x.r.expr) == expr;
}

// Points on lines 4 to 7: a 0, b 1, m 2, d 3.
const std::string kPts = "    point a(40, 0)\n    point b(40, 30)\n    point m(40, 15)\n    point d(0, 15)\n";

}  // namespace

CAD_TEST(arcs) {
  {
    const Read x = read(kPts + "    arc a b m\n");
    CAD_REQUIRE(ok(x, 4, 1));
    CAD_CHECK(arc_is(x, 0, 0, 1, 2, 8));
  }
  {  // The other arc between the same two points, and the order of the three names kept as written.
    const Read x = read(kPts + "    arc b a m\n    arc d a b\n");
    CAD_REQUIRE(ok(x, 4, 2));
    CAD_CHECK(arc_is(x, 0, 1, 0, 2, 8) && arc_is(x, 1, 3, 0, 1, 9));
  }
  {  // Lines and arcs mixed: one numbering in file order, other statements skipped.
    const Read x = read(kPts + "    line a m\n    fix a\n    arc a b m\n    radius e2 15\n    line b d\n    arc d a m\n"
                               "    tangent e1 e2\n");
    CAD_REQUIRE(ok(x, 4, 4));
    CAD_CHECK(line_is(x, 0, 0, 2, 8) && arc_is(x, 1, 0, 1, 2, 10) && line_is(x, 2, 1, 3, 12) && arc_is(x, 3, 3, 0, 2, 13));
  }
  {  // A point written between two elements is usable by the later one only.
    const Read x = read("    point a(0, 0)\n    point b(10, 0)\n    line a b\n    point c(5, 5)\n    arc b a c\n");
    CAD_REQUIRE(ok(x, 3, 2));
    CAD_CHECK(line_is(x, 0, 0, 1, 6) && arc_is(x, 1, 1, 0, 2, 8));
  }
  {  // The same arc twice is not this reader's business; nor is a center also used as an end elsewhere.
    const Read x = read(kPts + "    arc a b m\n    arc a b m\n    line m d\n");
    CAD_CHECK(ok(x, 4, 3) && arc_is(x, 1, 0, 1, 2, 9) && line_is(x, 2, 2, 3, 10));
  }
  // Nested blocks are not searched; a misspelled keyword is skipped.
  CAD_CHECK(ok(read(kPts + "    group {\n      arc a b m\n    }\n    arcs a b m\n    Arc a b m\n"), 4, 0));
  // A default SketchLine is a line.
  const m::SketchLine def{};
  CAD_CHECK(!def.arc && def.c == 0u);
  const m::SketchLine three{1, 2, 3};
  CAD_CHECK(!three.arc && three.c == 0u && three.p == 1u && three.q == 2u && three.stmt == 3u);
}

CAD_TEST(arc_errors) {
  // The form: exactly three arguments, no value, no block.
  CAD_CHECK(fails(read(kPts + "    arc\n"), E::bad_form, 8));
  CAD_CHECK(fails(read(kPts + "    arc a b\n"), E::bad_form, 8));
  CAD_CHECK(fails(read(kPts + "    arc a b m d\n"), E::bad_form, 8));
  CAD_CHECK(fails(read(kPts + "    arc a b m = 3\n"), E::bad_form, 8));
  CAD_CHECK(fails(read(kPts + "    arc a b m {\n    }\n"), E::bad_form, 8));
  // Each argument a name: the argument at fault.
  CAD_CHECK(fails(read(kPts + "    arc a b 3\n"), E::bad_form, 8, "3"));
  CAD_CHECK(fails(read(kPts + "    arc \"a\" b m\n"), E::bad_form, 8, "\"a\""));
  CAD_CHECK(fails(read(kPts + "    arc a b.c m\n"), E::bad_form, 8, "b.c"));
  CAD_CHECK(fails(read(kPts + "    arc a b m(1, 2)\n"), E::bad_form, 8, "m(1, 2)"));
  // No such point, or one written below: the name at fault.
  CAD_CHECK(fails(read(kPts + "    arc a b z\n"), E::unknown_point, 8, "z"));
  CAD_CHECK(fails(read(kPts + "    arc z b m\n"), E::unknown_point, 8, "z"));
  CAD_CHECK(fails(read(kPts + "    arc a b q\n    point q(1, 1)\n"), E::unknown_point, 8, "q"));
  CAD_CHECK(fails(read(kPts + "    arc a e1 m\n"), E::unknown_point, 8, "e1"));
  // Each argument finished before the next: a bad first name wins over a bad later one.
  CAD_CHECK(fails(read(kPts + "    arc z 3 y\n"), E::unknown_point, 8, "z"));
  CAD_CHECK(fails(read(kPts + "    arc a z 3\n"), E::unknown_point, 8, "z"));
  CAD_CHECK(fails(read(kPts + "    arc a 3 z\n"), E::bad_form, 8, "3"));
  // Two of the three points the same: the later name.
  CAD_CHECK(fails(read(kPts + "    arc a a m\n"), E::same_point, 8, "a"));
  CAD_CHECK(fails(read(kPts + "    arc a b a\n"), E::same_point, 8, "a"));
  CAD_CHECK(fails(read(kPts + "    arc a b b\n"), E::same_point, 8, "b"));
  {  // all three the same: the second name is reported (column of the second argument)
    const Read x = read(kPts + "    arc m m m\n");
    CAD_CHECK(fails(x, E::same_point, 8, "m") && x.tree.exprs[x.r.expr].column == 11u);
  }
  {  // a and b are fine, the third repeats the first: reported at the third
    const Read x = read(kPts + "    arc a b a\n");
    CAD_CHECK(fails(x, E::same_point, 8, "a") && x.tree.exprs[x.r.expr].column == 13u);
  }
  // Names resolved before sameness is judged: an unknown third name wins over a == a.
  CAD_CHECK(fails(read(kPts + "    arc a a z\n"), E::unknown_point, 8, "z"));
  // The first error in file order stops the walk, lines before it included.
  CAD_CHECK(fails(read(kPts + "    line a b\n    arc a b z\n    line a a\n"), E::unknown_point, 9, "z"));
  CAD_CHECK(fails(read(kPts + "    line a a\n    arc a b z\n"), E::same_point, 8, "a"));
  // An arc is not a line: a line statement keeps its two-argument form.
  CAD_CHECK(fails(read(kPts + "    line a b m\n"), E::bad_form, 8));
}
