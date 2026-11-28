// profile_sketch_test.cpp — acceptance tests for T-378: `profile sketch(<name>)` read as a polygon
// (cad/model/profile_sketch.hpp: is_sketch_profile, read_sketch_polygon, read_polygon_or_sketch;
// the seven new ProfileError values and their names; D-050, docs/algorithms/sketch.md).
//
// - the solved points of the sketch's loop, in walking order, in mm;
// - the sketch is looked up by name among the ops written above the using op, in the same block;
// - what is refused: the forms that are not `sketch(<name>)`, a sketch that is not there, one that
//   fails, and each way its lines are not one closed loop;
// - read_polygon_or_sketch reads a `polygon(...)` profile as read_polygon does.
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
#include "cad/model/profile_polygon.hpp"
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
  bool is_sketch = false;   // is_sketch_profile
  bool parsed = false;
};

// A part with `units mm` and the ops in `ops`; the readers are run on the op named "use".
Read read(std::string_view ops, std::string_view head = "") {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n" + std::string(head) + std::string(ops) + "}\n";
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
    out.is_sketch = m::is_sketch_profile(out.tree, op.stmt);
    out.parsed = true;
  }
  return out;
}

bool near(double a, double b) { return std::fabs(a - b) <= 1e-7; }

bool points_are(const m::PolygonResult& r, const std::vector<std::array<double, 2>>& want) {
  if (r.error != E::none || r.points.size() != want.size() || r.expr != 0u) return false;
  for (std::size_t i = 0; i < want.size(); ++i)
    if (!near(r.points[i][0], want[i][0]) || !near(r.points[i][1], want[i][1])) return false;
  return true;
}

// Error e at the profile statement (or, for missing, the op) on `line`; `expr` is the text of the
// expression named ("" for expr 0); no points. Both readers say the same.
bool fails(const Read& x, E e, std::uint32_t line, std::string_view expr = "") {
  if (!x.parsed) return false;
  for (const m::PolygonResult* r : {&x.r, &x.either}) {
    if (r->error != e || x.tree.statements[r->stmt].line != line || !r->points.empty()) return false;
    if (expr.empty()) {
      if (r->expr != 0u) return false;
    } else if (r->expr == 0u || l::format_expr(x.tree.exprs, r->expr) != expr) {
      return false;
    }
  }
  return true;
}

// A sketch of a rectangle 40 x 30 with a corner at (10, 5): 13 lines of file. Drawn roughly.
std::string rect(std::string_view name) {
  return "  op sketch \"" + std::string(name) +
         "\" {\n    point a(10, 5)\n    point b(48, 6)\n    point c(51, 34)\n    point d(9, 36)\n"
         "    line a b\n    line b c\n    line c d\n    line d a\n"
         "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    vertical e4\n"
         "    distance e1 40\n    distance e2 30\n  }\n";
}

// A sketch from its statements.
std::string sk(std::string_view name, std::string_view body) {
  return "  op sketch \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

// The using op, 4 lines: its profile is on its third line.
std::string use(std::string_view profile) {
  return "  op pocket \"use\" {\n    setup top\n    profile " + std::string(profile) + "\n    depth 5\n  }\n";
}

const char* const kTri = "    point a(0, 0)\n    point b(10, 0)\n    point c(0, 10)\n";

}  // namespace

CAD_TEST(the_solved_loop) {
  {  // The rectangle: the four corners where the constraints put them, in the order the lines walk.
    const Read x = read(rect("outline") + use("sketch(outline)"));
    CAD_REQUIRE(x.parsed && x.is_sketch);
    CAD_CHECK(points_are(x.r, {{10.0, 5.0}, {50.0, 5.0}, {50.0, 35.0}, {10.0, 35.0}}));
    CAD_CHECK(points_are(x.either, {{10.0, 5.0}, {50.0, 5.0}, {50.0, 35.0}, {10.0, 35.0}}));
    CAD_CHECK(x.tree.statements[x.r.stmt].keyword == "profile" && x.tree.statements[x.r.stmt].line == 22u);
  }
  {  // Lines in another order and written the other way round: the walk starts with the first line,
     // from its first point. Point p is on no line and is not in the outline.
    const Read x = read(sk("t", std::string(kTri) + "    point p(3, 3)\n    line c a\n    line b c\n    line b a\n") +
                        use("sketch(t)"));
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(points_are(x.r, {{0.0, 10.0}, {0.0, 0.0}, {10.0, 0.0}}));
  }
  {  // No constraints: the drawn positions, exactly.
    const Read x = read(sk("t", std::string(kTri) + "    line a b\n    line b c\n    line c a\n") + use("sketch(t)"));
    CAD_REQUIRE(x.parsed && x.r.error == E::none && x.r.points.size() == 3u);
    CAD_CHECK(x.r.points[1][0] == 10.0 && x.r.points[1][1] == 0.0 && x.r.points[2][0] == 0.0 && x.r.points[2][1] == 10.0);
  }
  {  // Parameters and the file's unit reach the sketch.
    const Read x = read(sk("t", "    point a(0, 0)\n    point b(w, 0)\n    point c(0, 2 * w)\n    line a b\n    line b c\n    line c a\n") +
                            use("sketch(t)"),
                        "  param w = 7\n");
    CAD_CHECK(x.parsed && points_are(x.r, {{0.0, 0.0}, {7.0, 0.0}, {0.0, 14.0}}));
  }
}

CAD_TEST(which_sketch) {
  const std::string tri = std::string(kTri) + "    line a b\n    line b c\n    line c a\n";
  {  // By name, among several, with other ops between.
    const Read x = read(rect("one") + sk("two", tri) + "  op pocket \"other\" {\n    setup top\n  }\n" + use("sketch(two)"));
    CAD_CHECK(x.parsed && points_are(x.r, {{0.0, 0.0}, {10.0, 0.0}, {0.0, 10.0}}));
    const Read y = read(rect("one") + sk("two", tri) + use("sketch(one)"));
    CAD_CHECK(y.parsed && y.r.error == E::none && y.r.points.size() == 4u);
  }
  // No sketch of that name: the name is the expression at fault. The profile is on line 3 + 7 + 3.
  CAD_CHECK(fails(read(sk("t", tri) + use("sketch(u)")), E::unknown_sketch, 13, "u"));
  CAD_CHECK(fails(read(use("sketch(t)")), E::unknown_sketch, 5, "t"));
  // A sketch written BELOW the op that uses it is not there yet.
  CAD_CHECK(fails(read(use("sketch(t)") + sk("t", tri)), E::unknown_sketch, 5, "t"));
  // An op of another kind with that name is not a sketch.
  CAD_CHECK(fails(read("  op pocket \"t\" {\n    setup top\n  }\n" + use("sketch(t)")), E::unknown_sketch, 8, "t"));
  // The op's own name is not looked at: `use` is the pocket itself.
  CAD_CHECK(fails(read(sk("t", tri) + use("sketch(use)")), E::unknown_sketch, 13, "use"));
}

CAD_TEST(forms) {
  const std::string tri = sk("t", std::string(kTri) + "    line a b\n    line b c\n    line c a\n");  // lines 3 to 10
  // No profile, two profiles.
  {
    const Read x = read(tri + "  op pocket \"use\" {\n    setup top\n  }\n");
    CAD_CHECK(fails(x, E::missing, 11) && !x.is_sketch);
    const Read y = read(tri + "  op pocket \"use\" {\n    profile sketch(t)\n    profile sketch(t)\n  }\n");
    CAD_CHECK(fails(y, E::duplicate, 13) && !y.is_sketch);
  }
  // Not `profile <Call>`.
  CAD_CHECK(fails(read(tri + use("sketch")), E::bad_form, 13));
  CAD_CHECK(fails(read(tri + use("sketch(t) 5")), E::bad_form, 13));
  CAD_CHECK(fails(read(tri + use("5")), E::bad_form, 13));
  // sketch(...) with the wrong arguments: the call is the expression at fault.
  for (const char* bad : {"sketch()", "sketch(t, t)", "sketch(name: t)", "sketch(\"t\")", "sketch(5)", "sketch(t.a)"}) {
    const Read x = read(tri + use(bad));
    CAD_CHECK(fails(x, E::bad_args, 13, bad) && x.is_sketch);
  }
  {  // Another shape: read_sketch_polygon says unknown_shape; read_polygon_or_sketch gives it to
     // read_polygon.
    const Read x = read(tri + use("polygon((1, 2), (30, 2), (1, 40))"));
    CAD_REQUIRE(x.parsed && !x.is_sketch);
    CAD_CHECK(x.r.error == E::unknown_shape && x.r.points.empty() &&
              l::format_expr(x.tree.exprs, x.r.expr) == "polygon((1, 2), (30, 2), (1, 40))");
    CAD_CHECK(points_are(x.either, {{1.0, 2.0}, {30.0, 2.0}, {1.0, 40.0}}));
    // ... and read_polygon's own refusals come through: a rect is unknown to it.
    const Read y = read(tri + use("rect(center: (1, 2), size: (3, 4))"));
    CAD_CHECK(y.parsed && !y.is_sketch && y.either.error == E::unknown_shape && y.r.error == E::unknown_shape);
    const Read z = read(tri + use("polygon((1, 2), (30, 2))"));
    CAD_CHECK(z.parsed && z.either.error == E::bad_args);
  }
}

CAD_TEST(sketches_that_cannot_be_a_profile) {
  // The sketch itself is refused (a point that is not there) or does not solve (contradictory): the
  // name is the expression at fault. The sketch's own error is the build's to report, at the sketch.
  CAD_CHECK(fails(read(sk("t", std::string(kTri) + "    line a b\n    line b c\n    line c a\n    fix z\n") + use("sketch(t)")),
                  E::sketch_failed, 14, "t"));
  CAD_CHECK(fails(read(sk("t", std::string(kTri) + "    line a b\n    line b c\n    line c a\n    fix a\n    fix b\n    distance a b 50\n") +
                       use("sketch(t)")),
                  E::sketch_failed, 16, "t"));
  // Not one closed loop.
  CAD_CHECK(fails(read(sk("t", kTri) + use("sketch(t)")), E::sketch_empty, 10, "t"));
  CAD_CHECK(fails(read(sk("t", "") + use("sketch(t)")), E::sketch_empty, 7, "t"));
  CAD_CHECK(fails(read(sk("t", std::string(kTri) + "    line a b\n    line b c\n") + use("sketch(t)")), E::sketch_open, 12, "t"));
  CAD_CHECK(fails(read(sk("t", std::string(kTri) + "    point d(5, 5)\n    line a b\n    line b c\n    line c a\n    line a d\n    line d b\n") +
                       use("sketch(t)")),
                  E::sketch_branching, 16, "t"));
  CAD_CHECK(fails(read(sk("t", std::string(kTri) +
                                   "    point d(20, 20)\n    point e(30, 20)\n    point f(20, 30)\n"
                                   "    line a b\n    line b c\n    line c a\n    line d e\n    line e f\n    line f d\n") +
                       use("sketch(t)")),
                  E::sketch_split, 19, "t"));
  CAD_CHECK(fails(read(sk("t", "    point a(0, 0)\n    point b(10, 0)\n    line a b\n    line b a\n") + use("sketch(t)")),
                  E::sketch_too_few, 11, "t"));
}

CAD_TEST(the_error_names) {
  const char* names[] = {"none",       "missing",    "duplicate",      "bad_form",      "unknown_shape", "bad_args",
                         "not_pair",   "eval",       "not_length",     "not_finite",    "not_positive",  "unknown_sketch",
                         "sketch_failed", "sketch_empty", "sketch_open", "sketch_branching", "sketch_split", "sketch_too_few"};
  for (std::size_t i = 0; i < 18; ++i) CAD_CHECK(m::error_name(static_cast<E>(i)) == names[i]);
  CAD_CHECK(m::error_name(static_cast<E>(18)) == "unknown" && m::error_name(static_cast<E>(255)) == "unknown");
  // The values are fixed: the new ones follow not_positive.
  CAD_CHECK(static_cast<int>(E::not_positive) == 10 && static_cast<int>(E::unknown_sketch) == 11);
  CAD_CHECK(static_cast<int>(E::sketch_failed) == 12 && static_cast<int>(E::sketch_empty) == 13);
  CAD_CHECK(static_cast<int>(E::sketch_open) == 14 && static_cast<int>(E::sketch_branching) == 15);
  CAD_CHECK(static_cast<int>(E::sketch_split) == 16 && static_cast<int>(E::sketch_too_few) == 17);
}
