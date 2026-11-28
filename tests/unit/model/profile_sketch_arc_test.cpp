// profile_sketch_arc_test.cpp — acceptance tests for T-390: `profile sketch(<name>)` refuses a sketch
// whose loop holds an arc, as `sketch_arc`, until the profile ops can cut lines and arcs
// (cad/model/profile_sketch.hpp, profile.hpp, error_names.hpp; D-055 point 9).
//
// - a loop with an arc (a slot, a D shape) is sketch_arc at the profile statement, expr = the name;
// - the loop's own errors and a sketch that does not solve come first;
// - a sketch of lines only reads as before;
// - the value 18 and its name.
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

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/error_names.hpp"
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
  m::PolygonResult r;       // read_sketch_polygon
  m::PolygonResult either;  // read_polygon_or_sketch
  bool parsed = false;
};

// A part with `units mm` and the ops in `ops`; the readers are run on the op named "use".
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
    out.r = m::read_sketch_polygon(ctx, op.stmt);
    out.either = m::read_polygon_or_sketch(ctx, op.stmt);
    out.parsed = true;
  }
  return out;
}

bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr) {
  if (!x.parsed) return false;
  for (const m::PolygonResult* r : {&x.r, &x.either}) {
    if (r->error != e || x.tree.statements[r->stmt].line != line || !r->points.empty()) return false;
    if (r->expr == 0u || l::format_expr(x.tree.exprs, r->expr) != expr) return false;
  }
  return true;
}

std::string sk(std::string_view name, std::string_view body) {
  return "  op sketch \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

// The using op, 4 lines: its profile is on its third line.
std::string use(std::string_view profile) {
  return "  op pocket \"use\" {\n    setup top\n    profile " + std::string(profile) + "\n    depth 5\n  }\n";
}

// A slot 40 x 20 drawn exactly and held by `fix`: 16 lines of file (the sketch statement on line 3,
// the using op's profile on line 21).
const char* const kSlot =
    "    point a(10, 10)\n    point b(50, 10)\n    point c(50, 30)\n    point d(10, 30)\n"
    "    point m(50, 20)\n    point n(10, 20)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
    "    fix a\n    fix b\n    fix c\n    fix d\n";

}  // namespace

CAD_TEST(an_arc_is_refused) {
  CAD_CHECK(fails(read(sk("slot", kSlot) + use("sketch(slot)")), E::sketch_arc, 21, "slot"));
  // A D shape: two points, a line and an arc; not too few, but an arc.
  CAD_CHECK(fails(read(sk("dee", "    point a(0, 0)\n    point b(20, 0)\n    point m(10, 0)\n    line a b\n    arc b a m\n"
                                 "    fix a\n    fix b\n") +
                       use("sketch(dee)")),
                  E::sketch_arc, 14, "dee"));
  // A lens: two arcs.
  CAD_CHECK(fails(read(sk("lens", "    point a(0, 0)\n    point b(20, 0)\n    point m(10, 5)\n    point n(10, -5)\n"
                                  "    arc a b n\n    arc b a m\n    fix a\n    fix b\n") +
                       use("sketch(lens)")),
                  E::sketch_arc, 15, "lens"));
  // The arc may come last in the loop: lines a b, b c, then the arc c a.
  CAD_CHECK(fails(read(sk("t", "    point a(0, 0)\n    point b(20, 0)\n    point c(20, 20)\n    point m(20, 0)\n"
                               "    line a b\n    line b c\n    arc c a b\n") +
                       use("sketch(t)")),
                  E::sketch_arc, 14, "t"));
}

CAD_TEST(what_comes_first) {
  // The loop's own errors: an arc whose end is on nothing is open, not sketch_arc.
  CAD_CHECK(fails(read(sk("t", "    point a(0, 0)\n    point b(20, 0)\n    point c(20, 20)\n    point m(20, 0)\n"
                               "    line a b\n    arc b c m\n") +
                       use("sketch(t)")),
                  E::sketch_open, 13, "t"));
  // Two loops, one with an arc: split.
  CAD_CHECK(fails(read(sk("t", "    point a(0, 0)\n    point b(20, 0)\n    point m(10, 0)\n    line a b\n    arc b a m\n"
                               "    point p(50, 0)\n    point q(60, 0)\n    point r(50, 10)\n    line p q\n    line q r\n    line r p\n") +
                       use("sketch(t)")),
                  E::sketch_split, 18, "t"));
  // A sketch that does not solve: an arc drawn with both ends on its center.
  CAD_CHECK(fails(read(sk("t", "    point a(5, 5)\n    point b(5, 5)\n    point m(5, 5)\n    line a b\n    arc b a m\n") +
                       use("sketch(t)")),
                  E::sketch_failed, 12, "t"));
  // Lines only: read as before.
  const Read x = read(sk("t", "    point a(0, 0)\n    point b(20, 0)\n    point c(20, 20)\n    point m(7, 7)\n"
                              "    line a b\n    line b c\n    line c a\n") +
                      use("sketch(t)"));
  CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 3u && x.either.error == E::none);
  CAD_CHECK(x.r.points[1][0] == 20.0 && x.r.points[2][1] == 20.0);
}

CAD_TEST(the_value_and_its_name) {
  CAD_CHECK(static_cast<int>(E::sketch_arc) == 18 && static_cast<int>(E::sketch_too_few) == 17);
  CAD_CHECK(m::error_name(E::sketch_arc) == "sketch_arc" && m::error_name(E::sketch_too_few) == "sketch_too_few");
  CAD_CHECK(m::error_name(static_cast<E>(19)) == "unknown");
}
