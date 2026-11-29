// pattern_along_test.cpp — acceptance tests for T-406: `pattern along_curve(sketch(<name>), count: n)`
// read into n places at equal lengths along the sketch's path (cad/model/pattern_along.hpp; D-057).
//
// - open: one line, one arc, a line then an arc, a chain that starts at its lower-numbered end point;
// - closed: the slot of two lines and two arcs, places on its lines and at its corner;
// - errors in order, each at its statement and node: missing, duplicate, bad_form, unknown_pattern,
//   bad_args, not_sketch, eval, not_count, unknown_sketch, sketch_failed, not_a_path, bad_path;
// - the five new names.
#include "cad/model/pattern_along.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::PatternError;
using P = std::array<double, 2>;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Read {
  l::SyntaxTree tree;
  m::AlongResult r;
  bool ran = false;
};

// Reads the pattern of the op named "use" in a part holding `ops`.
Read read(std::string_view ops) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n  param k = 3\n" + std::string(ops) + "}\n";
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
    out.r = m::read_along_curve(ctx, op.stmt);
    out.ran = true;
  }
  return out;
}

std::string use(std::string_view pattern_line) {
  return "  op hole \"use\" {\n    depth 1\n    " + std::string(pattern_line) + "\n  }\n";
}

const char* const kLine = "  op sketch \"r\" {\n    point a(10, 10)\n    point b(70, 10)\n    line a b\n    fix a\n    fix b\n  }\n";

// The slot of build_sketch_pocket_arcs_test.cpp: e1 the line from (11, 10) to (51, 10), e2 the arc
// about (51, 20) to (51, 30), e3 the line to (11, 30), e4 the arc about (11, 20) back to (11, 10).
const char* const kSlot =
    "  op sketch \"s\" {\n    point a(11, 10)\n    point b(49, 11)\n    point c(51, 29)\n    point d(9, 31)\n"
    "    point m(53, 19)\n    point n(8, 21)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
    "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
    "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n  }\n";

bool near(const P& p, double x, double y) { return std::fabs(p[0] - x) < 1e-6 && std::fabs(p[1] - y) < 1e-6; }

bool places(const Read& x, const std::vector<P>& want) {
  if (!x.ran || x.r.error != E::none || x.r.expr != 0u || x.r.points.size() != want.size()) return false;
  if (x.tree.statements[x.r.stmt].keyword != "pattern") return false;
  for (std::size_t i = 0; i < want.size(); ++i)
    if (!near(x.r.points[i], want[i][0], want[i][1])) return false;
  return true;
}

// The error, at the pattern statement, with points empty.
bool fails(const Read& x, E e) {
  return x.ran && x.r.error == e && x.r.points.empty() && x.tree.statements[x.r.stmt].keyword == "pattern";
}

// The node at fault is a Name with this text.
bool at_name(const Read& x, std::string_view text) {
  return x.r.expr != 0u && x.tree.exprs[x.r.expr].kind == l::ExprKind::Name && x.tree.exprs[x.r.expr].text == text;
}

// The node at fault is the pattern statement's argument (the along_curve call).
bool at_call(const Read& x) {
  const l::Statement& s = x.tree.statements[x.r.stmt];
  return !s.args.empty() && x.r.expr == s.args[0];
}

// The node at fault is the call's argument i (0 the curve, 1 the count).
bool at_arg(const Read& x, std::size_t i) {
  const l::Statement& s = x.tree.statements[x.r.stmt];
  if (s.args.empty()) return false;
  const l::Expr& c = x.tree.exprs[s.args[0]];
  return c.children.size() > i + 1 && x.r.expr == c.children[i + 1];
}

}  // namespace

CAD_TEST(open_paths) {
  CAD_CHECK(places(read(std::string(kLine) + use("pattern along_curve(sketch(r), count: 4)")),
                   {{10, 10}, {30, 10}, {50, 10}, {70, 10}}));
  // The count is an expression: param k = 3.
  CAD_CHECK(places(read(std::string(kLine) + use("pattern along_curve(sketch(r), count: k)")), {{10, 10}, {40, 10}, {70, 10}}));
  // One arc, a half circle of radius 10 about (40, 20) over the top.
  CAD_CHECK(places(read("  op sketch \"h\" {\n    point a(50, 20)\n    point b(30, 20)\n    point m(40, 20)\n"
                        "    arc a b m\n    fix a\n    fix b\n    fix m\n  }\n" +
                        use("pattern along_curve(sketch(h), count: 3)")),
                   {{50, 20}, {40, 30}, {30, 20}}));
  // The same arc written b to a about m runs under; the chain still starts at a (point 0) and walks
  // the arc backwards, clockwise from a: under the center.
  CAD_CHECK(places(read("  op sketch \"h\" {\n    point a(50, 20)\n    point b(30, 20)\n    point m(40, 20)\n"
                        "    arc b a m\n    fix a\n    fix b\n    fix m\n  }\n" +
                        use("pattern along_curve(sketch(h), count: 3)")),
                   {{50, 20}, {40, 10}, {30, 20}}));
  // A line 10 long then a quarter circle of radius 10 (5 pi long): three places, the middle on the arc.
  const double L = 10.0 + 5.0 * kPi;
  const double a2 = (L / 2.0 - 10.0) / 10.0;
  CAD_CHECK(places(read("  op sketch \"j\" {\n    point a(0, 0)\n    point b(10, 0)\n    point c(20, 10)\n    point m(10, 10)\n"
                        "    line a b\n    arc b c m\n    fix a\n    fix b\n    fix c\n    fix m\n  }\n" +
                        use("pattern along_curve(sketch(j), count: 3)")),
                   {{0, 0}, {10.0 + 10.0 * std::sin(a2), 10.0 - 10.0 * std::cos(a2)}, {20, 10}}));
  // The lower-numbered end starts the chain: q is point 0, so the places run from (70, 10).
  CAD_CHECK(places(read("  op sketch \"r\" {\n    point q(70, 10)\n    point p(10, 10)\n    line p q\n    fix p\n    fix q\n  }\n" +
                        use("pattern along_curve(sketch(r), count: 3)")),
                   {{70, 10}, {40, 10}, {10, 10}}));
}

CAD_TEST(closed_path) {
  // The slot: L = 80 + 20 pi. Four places: the start a, a quarter on e1, half at c, three quarters on e3.
  const double L = 80.0 + 20.0 * kPi;
  CAD_CHECK(places(read(std::string(kSlot) + use("pattern along_curve(sketch(s), count: 4)")),
                   {{11, 10}, {11.0 + L / 4.0, 10}, {51, 30}, {51.0 - (3.0 * L / 4.0 - 40.0 - 10.0 * kPi), 30}}));
  // Two places: the start and the opposite point, c.
  CAD_CHECK(places(read(std::string(kSlot) + use("pattern along_curve(sketch(s), count: 2)")), {{11, 10}, {51, 30}}));
}

CAD_TEST(the_statement) {
  const std::string sk(kLine);
  {  // missing: at the op.
    const Read x = read(sk + "  op hole \"use\" {\n    depth 1\n  }\n");
    CAD_CHECK(x.ran && x.r.error == E::missing && x.r.points.empty() && x.tree.statements[x.r.stmt].keyword == "op" && x.r.expr == 0u);
  }
  {  // duplicate: at the second.
    const Read x = read(sk + "  op hole \"use\" {\n    pattern along_curve(sketch(r), count: 2)\n    pattern along_curve(sketch(r), count: 3)\n  }\n");
    CAD_CHECK(fails(x, E::duplicate) && x.r.expr == 0u && x.tree.statements[x.r.stmt].line == 13u);
  }
  CAD_CHECK(fails(read(sk + use("pattern along_curve")), E::bad_form));
  CAD_CHECK(fails(read(sk + use("pattern along_curve(sketch(r), count: 2) = 3")), E::bad_form));
  {
    const Read x = read(sk + use("pattern points((1, 2), (3, 4))"));
    CAD_CHECK(fails(x, E::unknown_pattern) && at_call(x));
  }
  for (const char* bad : {"pattern along_curve(sketch(r))", "pattern along_curve(sketch(r), count: 2, start: 1)",
                          "pattern along_curve(curve: sketch(r), count: 2)", "pattern along_curve(sketch(r), 2)",
                          "pattern along_curve(sketch(r), number: 2)", "pattern along_curve(count: 2, sketch(r))"}) {
    const Read x = read(sk + use(bad));
    CAD_CHECK(fails(x, E::bad_args) && at_call(x));
  }
  for (const char* bad : {"pattern along_curve(r, count: 2)", "pattern along_curve(polygon(r), count: 2)",
                          "pattern along_curve(sketch(r, r), count: 2)", "pattern along_curve(sketch(\"r\"), count: 2)",
                          "pattern along_curve(sketch(name: r), count: 2)", "pattern along_curve(sketch(), count: 2)"}) {
    const Read x = read(sk + use(bad));
    CAD_CHECK(fails(x, E::not_sketch) && at_arg(x, 0));
  }
  {  // not_sketch comes before the count.
    const Read x = read(sk + use("pattern along_curve(r, count: 1)"));
    CAD_CHECK(fails(x, E::not_sketch));
  }
  {
    const Read x = read(sk + use("pattern along_curve(sketch(r), count: nope)"));
    CAD_CHECK(fails(x, E::eval) && at_arg(x, 1) && x.r.eval.error == m::EvalError::unknown_name);
  }
  for (const char* bad : {"pattern along_curve(sketch(r), count: 1)", "pattern along_curve(sketch(r), count: 2.5)",
                          "pattern along_curve(sketch(r), count: 3mm)", "pattern along_curve(sketch(r), count: 10001)",
                          "pattern along_curve(sketch(r), count: -2)"}) {
    const Read x = read(sk + use(bad));
    CAD_CHECK(fails(x, E::not_count) && at_arg(x, 1));
  }
  CAD_CHECK(read(sk + use("pattern along_curve(sketch(r), count: 10000)")).r.points.size() == 10000u);
  {  // The count comes before the name is looked up.
    const Read x = read(use("pattern along_curve(sketch(nope), count: 1)"));
    CAD_CHECK(fails(x, E::not_count));
  }
}

CAD_TEST(the_sketch) {
  {  // No sketch of that name; one written below the op is not seen either.
    const Read x = read(use("pattern along_curve(sketch(r), count: 3)") + std::string(kLine));
    CAD_CHECK(fails(x, E::unknown_sketch) && at_name(x, "r"));
    const Read y = read(std::string(kLine) + use("pattern along_curve(sketch(q), count: 3)"));
    CAD_CHECK(fails(y, E::unknown_sketch) && at_name(y, "q"));
  }
  {  // A sketch that does not solve: two fixed points 60 apart with a distance of 10.
    const Read x = read("  op sketch \"r\" {\n    point a(10, 10)\n    point b(70, 10)\n    line a b\n    fix a\n    fix b\n"
                        "    distance e1 10\n  }\n" + use("pattern along_curve(sketch(r), count: 3)"));
    CAD_CHECK(fails(x, E::sketch_failed) && at_name(x, "r"));
  }
  {  // Not one path: a T (branching), two separate lines (split), a sketch with no element.
    const Read t = read("  op sketch \"t\" {\n    point a(0, 0)\n    point b(10, 0)\n    point c(20, 0)\n    point d(10, 10)\n"
                        "    line a b\n    line b c\n    line b d\n    fix a\n    fix b\n    fix c\n    fix d\n  }\n" +
                        use("pattern along_curve(sketch(t), count: 3)"));
    CAD_CHECK(fails(t, E::not_a_path) && at_name(t, "t"));
    const Read s = read("  op sketch \"t\" {\n    point a(0, 0)\n    point b(10, 0)\n    point c(20, 0)\n    point d(30, 0)\n"
                        "    line a b\n    line c d\n    fix a\n    fix b\n    fix c\n    fix d\n  }\n" +
                        use("pattern along_curve(sketch(t), count: 3)"));
    CAD_CHECK(fails(s, E::not_a_path) && at_name(s, "t"));
    const Read e = read("  op sketch \"t\" {\n    point a(0, 0)\n    fix a\n  }\n" + use("pattern along_curve(sketch(t), count: 3)"));
    CAD_CHECK(fails(e, E::not_a_path) && at_name(e, "t"));
  }
  {  // A line whose two ends solve to one place: path_points' degenerate.
    const Read x = read("  op sketch \"z\" {\n    point a(5, 5)\n    point b(5, 5)\n    line a b\n    fix a\n    fix b\n  }\n" +
                        use("pattern along_curve(sketch(z), count: 3)"));
    CAD_CHECK(fails(x, E::bad_path) && at_name(x, "z"));
  }
}

CAD_TEST(names) {
  CAD_CHECK(m::error_name(E::all_skipped) == "all_skipped");
  CAD_CHECK(m::error_name(E::not_sketch) == "not_sketch");
  CAD_CHECK(m::error_name(E::unknown_sketch) == "unknown_sketch");
  CAD_CHECK(m::error_name(E::sketch_failed) == "sketch_failed");
  CAD_CHECK(m::error_name(E::not_a_path) == "not_a_path");
  CAD_CHECK(m::error_name(E::bad_path) == "bad_path");
  CAD_CHECK(m::error_name(static_cast<E>(static_cast<int>(E::bad_path) + 1)) == "unknown");
}
