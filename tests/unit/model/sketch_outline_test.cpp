// sketch_outline_test.cpp — acceptance tests for T-395: `profile sketch(<name>)` read as the edges of
// an outline of lines and arcs (cad/model/profile_sketch.hpp: read_sketch_outline; D-056 point 1).
//
// - edge k starts at the loop's k-th solved point; a line is a line; an arc carries its solved center
//   and is anticlockwise when the walk passes it from its first point to its second, clockwise
//   otherwise;
// - a sketch of lines only gives line edges at the polygon's points;
// - the errors are those of read_sketch_polygon, with the same statement and expression, except that
//   an arc is not one of them;
// - read_sketch_polygon is unchanged (an arc is still sketch_arc there).
#include "cad/model/profile_sketch.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/outline_ring.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::ProfileError;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::OutlineResult o;
  m::PolygonResult poly;
  bool parsed = false;
};

Read read(std::string_view ops) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n" + std::string(ops) + "}\n";
  if (!l::parse_file(l::tokenize(src), out.tree, d) || out.tree.statements.empty()) return out;
  const m::OpsResult os = m::collect_ops(out.tree, out.tree.root);
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  if (os.error != m::OpsError::none || p.error != m::ParamError::none || u.error != m::UnitsError::none) return out;
  m::OpContext ctx;
  ctx.tree = &out.tree;
  ctx.params = std::span<const m::Param>(p.params.data(), p.params.size());
  ctx.file_factor = u.factor;
  ctx.tol = 1e-6;
  for (const m::OpRecord& op : os.ops) {
    if (op.name != "use") continue;
    out.o = m::read_sketch_outline(ctx, op.stmt);
    out.poly = m::read_sketch_polygon(ctx, op.stmt);
    out.parsed = true;
  }
  return out;
}

bool near(double a, double b) { return std::fabs(a - b) <= 1e-7; }

bool line_at(const cad::geom::OutlineEdge& e, double x, double y) { return !e.arc && near(e.start.x, x) && near(e.start.y, y); }
bool arc_at(const cad::geom::OutlineEdge& e, double x, double y, double cx, double cy, bool ccw) {
  return e.arc && near(e.start.x, x) && near(e.start.y, y) && near(e.center.x, cx) && near(e.center.y, cy) && e.ccw == ccw;
}

bool ok(const Read& x, std::size_t n) {
  return x.parsed && x.o.error == E::none && x.o.edges.size() == n && x.o.expr == 0u &&
         x.tree.statements[x.o.stmt].keyword == "profile";
}

bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr) {
  if (!x.parsed || x.o.error != e || !x.o.edges.empty() || x.tree.statements[x.o.stmt].line != line) return false;
  if (expr.empty()) return x.o.expr == 0u;
  return x.o.expr != 0u && l::format_expr(x.tree.exprs, x.o.expr) == expr;
}

std::string sk(std::string_view name, std::string_view body) {
  return "  op sketch \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

std::string use(std::string_view profile) {
  return "  op pocket \"use\" {\n    setup top\n    profile " + std::string(profile) + "\n    depth 5\n  }\n";
}

// A slot drawn roughly, solved by its constraints (a fixed where drawn) to (11, 10) (51, 10) (51, 30)
// (11, 30), centers (51, 20) and (11, 20).
const char* const kSlot =
    "    point a(11, 10)\n    point b(49, 11)\n    point c(51, 29)\n    point d(9, 31)\n"
    "    point m(53, 19)\n    point n(8, 21)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
    "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
    "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n";

}  // namespace

CAD_TEST(a_slot) {
  const Read x = read(sk("slot", kSlot) + use("sketch(slot)"));
  CAD_REQUIRE(ok(x, 4));
  CAD_CHECK(line_at(x.o.edges[0], 11, 10));
  CAD_CHECK(arc_at(x.o.edges[1], 51, 10, 51, 20, true));
  CAD_CHECK(line_at(x.o.edges[2], 51, 30));
  CAD_CHECK(arc_at(x.o.edges[3], 11, 30, 11, 20, true));
  // The polygon reader still refuses it.
  CAD_CHECK(x.poly.error == E::sketch_arc);
  // And the edges make the slot's ring.
  const cad::geom::OutlineRing r = cad::geom::outline_ring(x.o.edges, 1e-6);
  CAD_CHECK(r.error == cad::geom::RingError::none && !r.reversed && r.ring.edges.size() == 4u);
}

CAD_TEST(the_turn_as_walked) {
  // The arcs written the other way round (arc c b m, arc a d n): the walk passes them from their
  // second point to their first, so they are clockwise as walked... and the walk itself follows the
  // first element from its first point: here e1 = line a b, so the walk is a b c d as before.
  const char* const kBack =
      "    point a(10, 10)\n    point b(50, 10)\n    point c(50, 30)\n    point d(10, 30)\n"
      "    point m(50, 20)\n    point n(10, 20)\n"
      "    line a b\n    arc c b m\n    line c d\n    arc a d n\n"
      "    fix a\n    fix b\n    fix c\n    fix d\n";
  const Read x = read(sk("t", kBack) + use("sketch(t)"));
  CAD_REQUIRE(ok(x, 4));
  CAD_CHECK(line_at(x.o.edges[0], 10, 10) && arc_at(x.o.edges[1], 50, 10, 50, 20, false));
  CAD_CHECK(line_at(x.o.edges[2], 50, 30) && arc_at(x.o.edges[3], 10, 30, 10, 20, false));
  // Walked from the other end: the first element is the arc b c m, walked b -> c (anticlockwise).
  const char* const kArcFirst =
      "    point a(10, 10)\n    point b(50, 10)\n    point c(50, 30)\n    point d(10, 30)\n"
      "    point m(50, 20)\n    point n(10, 20)\n"
      "    arc b c m\n    line a b\n    line c d\n    arc d a n\n"
      "    fix a\n    fix b\n    fix c\n    fix d\n";
  const Read y = read(sk("t", kArcFirst) + use("sketch(t)"));
  CAD_REQUIRE(ok(y, 4));
  CAD_CHECK(arc_at(y.o.edges[0], 50, 10, 50, 20, true) && line_at(y.o.edges[1], 50, 30));
  CAD_CHECK(arc_at(y.o.edges[2], 10, 30, 10, 20, true) && line_at(y.o.edges[3], 10, 10));
  // A D shape: two edges.
  const Read dee = read(sk("dee", "    point a(0, 0)\n    point b(20, 0)\n    point m(10, 0)\n    line a b\n    arc b a m\n"
                                  "    fix a\n    fix b\n    fix m\n") + use("sketch(dee)"));
  CAD_REQUIRE(ok(dee, 2));
  CAD_CHECK(line_at(dee.o.edges[0], 0, 0) && arc_at(dee.o.edges[1], 20, 0, 10, 0, true));
}

CAD_TEST(lines_only) {
  const Read x = read(sk("t", "    point a(0, 0)\n    point b(20, 0)\n    point c(20, 20)\n    point m(7, 7)\n"
                              "    line a b\n    line b c\n    line c a\n") + use("sketch(t)"));
  CAD_REQUIRE(ok(x, 3));
  CAD_CHECK(line_at(x.o.edges[0], 0, 0) && line_at(x.o.edges[1], 20, 0) && line_at(x.o.edges[2], 20, 20));
  CAD_REQUIRE(x.poly.error == E::none && x.poly.points.size() == 3u);
  for (std::size_t k = 0; k < 3; ++k)
    CAD_CHECK(x.o.edges[k].start.x == x.poly.points[k][0] && x.o.edges[k].start.y == x.poly.points[k][1]);
}

CAD_TEST(the_errors_are_the_polygons) {
  // The same refusals as read_sketch_polygon, at the same statement and expression.
  const std::vector<std::string> cases = {
      use("sketch(nope)"),
      use("sketch(a, b)"),
      use("sketch()"),
      use("sketch(\"t\")"),
      sk("t", "    point a(0, 0)\n    point b(20, 0)\n    point c(20, 20)\n    line a b\n    line b c\n") + use("sketch(t)"),
      sk("t", "    point a(5, 5)\n    point b(5, 5)\n    point m(5, 5)\n    line a b\n    arc b a m\n") + use("sketch(t)"),
      sk("t", "    point a(0, 0)\n    point b(20, 0)\n    line a b\n    line b a\n") + use("sketch(t)"),
      sk("t", "") + use("sketch(t)"),
      "  op pocket \"use\" {\n    setup top\n    depth 5\n  }\n",
      "  op pocket \"use\" {\n    setup top\n    profile sketch(t)\n    profile sketch(t)\n    depth 5\n  }\n",
      use("polygon((0, 0), (1, 0), (0, 1))"),
  };
  for (const std::string& c : cases) {
    const Read x = read(c);
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.o.error != E::none && x.o.error == x.poly.error && x.o.stmt == x.poly.stmt && x.o.expr == x.poly.expr &&
              x.o.edges.empty());
  }
  CAD_CHECK(fails(read(use("sketch(nope)")), E::unknown_sketch, 5, "nope"));
  CAD_CHECK(fails(read(sk("t", "    point a(0, 0)\n    point b(20, 0)\n    line a b\n    line b a\n") + use("sketch(t)")),
                  E::sketch_too_few, 11, "t"));
  CAD_CHECK(fails(read(use("polygon((0, 0), (1, 0), (0, 1))")), E::unknown_shape, 5, "polygon((0, 0), (1, 0), (0, 1))"));
}
