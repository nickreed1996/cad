// profile_shape_test.cpp — acceptance tests for T-273: read_profile_shape (cad/model/profile_shape.hpp)
// reads an op's `profile` and `corner_radius` statements into one record: which of the six shapes it
// is and that shape's numbers in millimetres.
//
// - each shape: rect, rounded_rect, polygon, rounded_polygon, slot, circle, with only its own fields
//   set; the file's unit and parameters apply;
// - errors as the op runners report them: the profile reader's own error at its statement and
//   expression, an unreadable corner_radius, corner_radius on a slot or a circle (bad_form at the
//   corner_radius statement), in the order profile then corner_radius; a failure carries no shape;
// - other statements of the op are not looked at.
#include "cad/model/profile_shape.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using K = m::ProfileKind;
using Points = std::vector<std::array<double, 2>>;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::ProfileShape s;
  bool ok = false;
};

// `op contour "c" {` is line 4 and `body` starts on line 5.
Read read(std::string_view body, std::string_view units = "mm") {
  Read r;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n  param w = 40\n  op contour \"c\" {\n" +
                          std::string(body) + "  }\n}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), r.tree, d)) return r;
  const m::ParamsResult params = m::collect_params(r.tree, r.tree.root);
  const m::FileUnits u = m::file_units(r.tree, r.tree.root);
  const m::OpsResult ops = m::collect_ops(r.tree, r.tree.root);
  if (params.error != m::ParamError::none || u.error != m::UnitsError::none || ops.error != m::OpsError::none ||
      ops.ops.size() != 1u)
    return r;
  m::OpContext ctx;
  ctx.tree = &r.tree;
  ctx.params = params.params;
  ctx.file_factor = u.factor;
  r.s = m::read_profile_shape(ctx, ops.ops[0]);
  r.ok = true;
  return r;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }
bool pair_is(std::array<double, 2> a, double x, double y) { return near(a[0], x) && near(a[1], y); }

// A success of this kind with exactly these numbers; every field the kind does not use is zero/empty.
bool shape_is(const Read& r, K kind, std::array<double, 2> center, std::array<double, 2> size, double diameter,
              double radius, const Points& points) {
  if (!r.ok || r.s.run.error != m::RunError::none || r.s.kind != kind) return false;
  if (!pair_is(r.s.center, center[0], center[1]) || !pair_is(r.s.size, size[0], size[1])) return false;
  if (!near(r.s.diameter, diameter) || !near(r.s.radius, radius) || r.s.points.size() != points.size()) return false;
  for (std::size_t i = 0; i < points.size(); ++i)
    if (!pair_is(r.s.points[i], points[i][0], points[i][1])) return false;
  // The other fields of the RunResult stay at their defaults.
  return r.s.run.arg == m::ArgError::none && r.s.run.profile == m::ProfileError::none && r.s.run.stmt == 0u &&
         r.s.run.expr == 0u;
}

// A failure at the statement `keyword` on `line`, with an empty shape.
bool failed(const Read& r, m::RunError e, std::string_view keyword, std::uint32_t line) {
  if (!r.ok || r.s.run.error != e || r.s.run.stmt >= r.tree.statements.size()) return false;
  const l::Statement& s = r.tree.statements[r.s.run.stmt];
  if (s.keyword != keyword || s.line != line) return false;
  return r.s.kind == K::rect && pair_is(r.s.center, 0, 0) && pair_is(r.s.size, 0, 0) && near(r.s.diameter, 0) &&
         near(r.s.radius, 0) && r.s.points.empty();
}

const char* const kRect = "    profile rect(center: (50, 30), size: (w, 12))\n";
const char* const kSlot = "    profile slot(center: (50, 30), size: (w, 12))\n";
const char* const kCircle = "    profile circle(center: (50, 30), diameter: w)\n";
const char* const kPoly = "    profile polygon((10, 10), (60, 10), (w, 45))\n";

}  // namespace

CAD_TEST(the_six_shapes) {
  CAD_CHECK(shape_is(read(kRect), K::rect, {50, 30}, {40, 12}, 0, 0, {}));
  CAD_CHECK(shape_is(read(std::string(kRect) + "    corner_radius 3\n"), K::rounded_rect, {50, 30}, {40, 12}, 0, 3, {}));
  CAD_CHECK(shape_is(read(kPoly), K::polygon, {0, 0}, {0, 0}, 0, 0, {{10, 10}, {60, 10}, {40, 45}}));
  CAD_CHECK(shape_is(read(std::string(kPoly) + "    corner_radius w / 16\n"), K::rounded_polygon, {0, 0}, {0, 0}, 0, 2.5,
                     {{10, 10}, {60, 10}, {40, 45}}));
  CAD_CHECK(shape_is(read(kSlot), K::slot, {50, 30}, {40, 12}, 0, 0, {}));
  CAD_CHECK(shape_is(read(kCircle), K::circle, {50, 30}, {0, 0}, 40, 0, {}));
  // corner_radius may come before the profile: the statements are found by keyword.
  CAD_CHECK(shape_is(read("    corner_radius 3\n" + std::string(kRect)), K::rounded_rect, {50, 30}, {40, 12}, 0, 3, {}));
}

CAD_TEST(units) {
  // The file's unit applies to plain numbers; a number with its own unit keeps it.
  CAD_CHECK(shape_is(read("    profile rect(center: (2, 1), size: (1, 0.5))\n    corner_radius 0.125\n", "in"), K::rounded_rect,
                     {50.8, 25.4}, {25.4, 12.7}, 0, 3.175, {}));
  CAD_CHECK(shape_is(read("    profile circle(center: (2, 1), diameter: 10mm)\n", "in"), K::circle, {50.8, 25.4}, {0, 0}, 10,
                     0, {}));
  CAD_CHECK(shape_is(read("    profile rect(center: (50, 30), size: (40, 12))\n    corner_radius 0.125in\n"), K::rounded_rect,
                     {50, 30}, {40, 12}, 0, 3.175, {}));
}

CAD_TEST(other_statements_are_not_read) {
  CAD_CHECK(shape_is(read("    setup top\n" + std::string(kRect) + "    depth nosuch\n    height -1\n    plane QQ\n"), K::rect,
                     {50, 30}, {40, 12}, 0, 0, {}));
  // The shape's own validity is the solid builder's business: a huge radius still reads.
  CAD_CHECK(shape_is(read(std::string(kRect) + "    corner_radius 500\n"), K::rounded_rect, {50, 30}, {40, 12}, 0, 500, {}));
}

CAD_TEST(profile_errors) {
  using P = m::ProfileError;
  {  // no profile statement: reported at the op
    const Read r = read("    corner_radius 3\n");
    CAD_CHECK(failed(r, m::RunError::profile, "op", 4) && r.s.run.profile == P::missing);
  }
  {  // a shape no reader takes: the polygon reader, asked last, says so
    const Read r = read("    profile ring(center: (50, 30), diameter: 40)\n");
    CAD_CHECK(failed(r, m::RunError::profile, "profile", 5) && r.s.run.profile == P::unknown_shape);
  }
  {  // each reader's own error is reported as it is, not as unknown_shape from a later reader
    const Read a = read("    profile rect(center: (50, 30), size: (0, 12))\n");
    CAD_CHECK(failed(a, m::RunError::profile, "profile", 5) && a.s.run.profile != P::unknown_shape &&
              a.s.run.profile != P::none && a.s.run.expr != 0u);
    const Read b = read("    profile slot(center: (50, 30), size: (0, 12))\n");
    CAD_CHECK(failed(b, m::RunError::profile, "profile", 5) && b.s.run.profile == a.s.run.profile);
    const Read c = read("    profile circle(center: (50, 30), diameter: 0)\n");
    CAD_CHECK(failed(c, m::RunError::profile, "profile", 5) && c.s.run.profile != P::unknown_shape &&
              c.s.run.profile != P::none && c.s.run.expr != 0u);
    const Read d = read("    profile polygon((10, 10), (60, 10))\n");
    CAD_CHECK(failed(d, m::RunError::profile, "profile", 5) && d.s.run.profile != P::unknown_shape &&
              d.s.run.profile != P::none);
    const Read e = read("    profile circle(center: (50, 30))\n");
    CAD_CHECK(failed(e, m::RunError::profile, "profile", 5) && e.s.run.profile != P::unknown_shape);
  }
  {  // two profile statements
    const Read r = read(std::string(kRect) + kCircle);
    CAD_CHECK(r.ok && r.s.run.error == m::RunError::profile && r.s.run.profile == P::duplicate);
  }
}

CAD_TEST(corner_radius_errors) {
  using A = m::ArgError;
  {  // unreadable: its own error, statement and expression
    const Read r = read(std::string(kRect) + "    corner_radius 0\n");
    CAD_CHECK(failed(r, m::RunError::argument, "corner_radius", 6) && r.s.run.arg != A::none && r.s.run.arg != A::missing &&
              r.s.run.arg != A::bad_form && r.s.run.expr != 0u);
    const Read q = read(std::string(kPoly) + "    corner_radius nosuch\n");
    CAD_CHECK(failed(q, m::RunError::argument, "corner_radius", 6) && q.s.run.arg != A::none && q.s.run.expr != 0u);
    const Read d = read(std::string(kRect) + "    corner_radius 3\n    corner_radius 3\n");
    CAD_CHECK(d.ok && d.s.run.error == m::RunError::argument && d.s.run.arg == A::duplicate);
  }
  {  // a slot and a circle take none: bad_form at the statement, no expression
    const Read s = read(std::string(kSlot) + "    corner_radius 3\n");
    CAD_CHECK(failed(s, m::RunError::argument, "corner_radius", 6) && s.s.run.arg == A::bad_form && s.s.run.expr == 0u);
    const Read c = read("    corner_radius 3\n" + std::string(kCircle));
    CAD_CHECK(failed(c, m::RunError::argument, "corner_radius", 5) && c.s.run.arg == A::bad_form && c.s.run.expr == 0u);
    // ... and an unreadable one on a slot is reported as unreadable, not as bad_form
    const Read u = read(std::string(kSlot) + "    corner_radius 0\n");
    CAD_CHECK(failed(u, m::RunError::argument, "corner_radius", 6) && u.s.run.arg != A::bad_form && u.s.run.expr != 0u);
  }
  {  // the profile's error comes first, wherever the statements are
    const Read r = read("    corner_radius 0\n    profile ring(center: (50, 30), diameter: 40)\n");
    CAD_CHECK(failed(r, m::RunError::profile, "profile", 6));
  }
}
