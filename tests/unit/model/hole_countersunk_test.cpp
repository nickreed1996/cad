// hole_countersunk_test.cpp — acceptance tests for T-304: `type countersunk` in read_hole_type
// (cad/model/hole.hpp, D-026).
//
//     op hole "m" { type countersunk; diameter 5.5; depth 15; countersink_diameter 10.4; countersink_angle 90deg }
//
// - a countersunk hole: kind countersunk, the drill diameter from `diameter`, the countersink's
//   diameter in mm and its included angle in radians; the angle is 90 degrees when left out;
// - the errors in order: bad_type, diameter, countersink, countersink_small, countersink_angle,
//   extra_counterbore — each at the statement it names;
// - extra_countersink: any other kind with either countersink statement, after that kind's own
//   checks;
// - the other kinds read as before, with both countersink fields 0; the enum values are fixed.
#include "cad/model/hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::HoleError;
using m::HoleKind;

namespace {

const double kPi = 3.14159265358979323846;

struct Read {
  l::SyntaxTree tree;
  m::HoleSpec r;
  bool parsed = false;
};

// part p { units <units> / [params] / op hole "h" { <body lines> } }: the op is statement 2 (3 with a
// params line) and its body statements follow in order, one per line from line 4 (5).
Read read(std::string_view body, std::string_view units = "mm", std::string_view params = "") {
  Read out;
  std::string s = "part p {\n  units " + std::string(units) + "\n";
  if (!params.empty()) s += "  " + std::string(params) + "\n";
  s += "  op hole \"h\" {\n" + std::string(body) + "  }\n}\n";
  std::vector<l::Diagnostic> d;
  out.parsed = l::parse_file(l::tokenize(s), out.tree, d) && !out.tree.statements.empty();
  if (!out.parsed) return out;
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  const l::StmtId op = params.empty() ? 2u : 3u;
  out.r = m::read_hole_type(out.tree, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
  return out;
}

bool near(double a, double b) { return std::fabs(a - b) <= 1e-12; }

// The failure state: error e at the statement on `line` whose keyword is `keyword`, nothing filled in.
bool fails(const Read& x, HoleError e, std::uint32_t line, std::string_view keyword) {
  return x.parsed && x.r.error == e && x.r.stmt < x.tree.statements.size() && x.tree.statements[x.r.stmt].line == line &&
         x.tree.statements[x.r.stmt].keyword == keyword && x.r.kind == HoleKind::drilled && x.r.thread == nullptr &&
         !(x.r.drill_diameter > 0.0) && !(x.r.drill_diameter < 0.0) && !(x.r.countersink_diameter > 0.0) &&
         !(x.r.countersink_angle > 0.0) && !(x.r.counterbore_diameter > 0.0) && !(x.r.counterbore_depth > 0.0);
}

// A good countersunk hole of 5.5 with the countersink 10.4 across, and this angle statement.
std::string with_angle(std::string_view angle_line) {
  return "    type countersunk\n    diameter 5.5\n    countersink_diameter 10.4\n" + std::string(angle_line);
}

// The angle statement on line 7 is refused as countersink_angle.
bool bad_angle(std::string_view angle_line, std::string_view params = "") {
  return fails(read(with_angle(angle_line), "mm", params), HoleError::countersink_angle, params.empty() ? 7u : 8u,
               "countersink_angle");
}

}  // namespace

CAD_TEST(a_countersunk_hole) {
  {
    const Read x = read("    type countersunk\n    diameter 5.5\n    depth 15\n    countersink_diameter 10.4\n    countersink_angle 90deg\n");
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.error == HoleError::none && x.r.kind == HoleKind::countersunk && x.r.thread == nullptr);
    CAD_CHECK(near(x.r.drill_diameter, 5.5) && near(x.r.countersink_diameter, 10.4) && near(x.r.countersink_angle, kPi / 2.0));
    CAD_CHECK(x.tree.statements[x.r.stmt].keyword == "type" && x.r.diameter.error == m::ArgError::none && near(x.r.diameter.mm, 5.5));
    CAD_CHECK(!(x.r.counterbore_diameter > 0.0) && !(x.r.counterbore_depth > 0.0));
  }
  {  // the angle left out: 90 degrees
    const Read x = read("    type countersunk\n    diameter 5.5\n    countersink_diameter 10.4\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::none && x.r.kind == HoleKind::countersunk && near(x.r.countersink_angle, kPi / 2.0));
  }
  {  // other angles, in any unit of angle, from expressions and parameters, in any order
    const Read a = read("    countersink_angle 82deg\n    countersink_diameter c\n    diameter c / 2\n    type countersunk\n", "mm", "param c = 8");
    CAD_REQUIRE(a.parsed);
    CAD_CHECK(a.r.error == HoleError::none && near(a.r.countersink_angle, 82.0 * kPi / 180.0) && near(a.r.drill_diameter, 4.0) &&
              near(a.r.countersink_diameter, 8.0));
    const Read b = read(with_angle("    countersink_angle 2 * 60deg\n"));
    CAD_CHECK(b.parsed && b.r.error == HoleError::none && near(b.r.countersink_angle, 2.0 * kPi / 3.0));
    const Read c = read(with_angle("    countersink_angle a\n"), "mm", "param a = 100deg");
    CAD_CHECK(c.parsed && c.r.error == HoleError::none && near(c.r.countersink_angle, 100.0 * kPi / 180.0));
    const Read e = read(with_angle("    countersink_angle 1.5rad\n"));
    CAD_CHECK(e.parsed && e.r.error == HoleError::none && near(e.r.countersink_angle, 1.5));
    CAD_CHECK(read(with_angle("    countersink_angle 179deg\n")).r.error == HoleError::none);
    CAD_CHECK(read(with_angle("    countersink_angle 1deg\n")).r.error == HoleError::none);
  }
  {  // inches: both diameters in the file's unit, the angle untouched by it
    const Read x = read("    type countersunk\n    diameter 0.25\n    countersink_diameter 0.5\n    countersink_angle 82deg\n", "in");
    CAD_CHECK(x.parsed && x.r.error == HoleError::none && near(x.r.drill_diameter, 6.35) && near(x.r.countersink_diameter, 12.7) &&
              near(x.r.countersink_angle, 82.0 * kPi / 180.0));
  }
}

CAD_TEST(the_errors_in_order) {
  // bad_type: countersunk takes no argument — before anything else is read
  CAD_CHECK(fails(read("    type countersunk \"M5\"\n    diameter 0\n"), HoleError::bad_type, 4, "type"));
  CAD_CHECK(fails(read("    type countersunk 90deg\n"), HoleError::bad_type, 4, "type"));
  // diameter: before the countersink statements
  {
    const Read x = read("    type countersunk\n    countersink_diameter 0\n    countersink_angle 500deg\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::diameter && x.r.diameter.error == m::ArgError::missing);
    const Read y = read("    type countersunk\n    diameter 0\n    countersink_diameter 0\n");
    CAD_CHECK(fails(y, HoleError::diameter, 5, "diameter") && y.r.diameter.error == m::ArgError::not_positive);
  }
  // countersink: the diameter statement missing, twice, not a length, not positive
  {
    const Read x = read("    type countersunk\n    diameter 5.5\n    countersink_angle 500deg\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::countersink && x.r.diameter.error == m::ArgError::missing &&
              x.tree.statements[x.r.stmt].keyword == "op" && x.r.kind == HoleKind::drilled);
    const Read y = read("    type countersunk\n    diameter 5.5\n    countersink_diameter 10\n    countersink_diameter 11\n");
    CAD_CHECK(fails(y, HoleError::countersink, 7, "countersink_diameter") && y.r.diameter.error == m::ArgError::duplicate);
    const Read z = read("    type countersunk\n    diameter 5.5\n    countersink_diameter 90deg\n    countersink_angle 500deg\n");
    CAD_CHECK(fails(z, HoleError::countersink, 6, "countersink_diameter") && z.r.diameter.error == m::ArgError::not_length &&
              z.r.expr == z.r.diameter.expr && z.r.expr != 0u);
    const Read w = read("    type countersunk\n    diameter 5.5\n    countersink_diameter 0\n");
    CAD_CHECK(fails(w, HoleError::countersink, 6, "countersink_diameter") && w.r.diameter.error == m::ArgError::not_positive);
    const Read v = read("    type countersunk\n    diameter 5.5\n    countersink_diameter nope\n");
    CAD_CHECK(fails(v, HoleError::countersink, 6, "countersink_diameter") && v.r.diameter.error == m::ArgError::eval);
  }
  // countersink_small: not wider than the hole — before the angle is read
  CAD_CHECK(fails(read("    type countersunk\n    diameter 5.5\n    countersink_diameter 5.5\n    countersink_angle 500deg\n"),
                  HoleError::countersink_small, 6, "countersink_diameter"));
  CAD_CHECK(fails(read("    type countersunk\n    countersink_diameter 4\n    diameter 5.5\n"), HoleError::countersink_small, 5,
                  "countersink_diameter"));
  CAD_CHECK(read("    type countersunk\n    diameter 5.5\n    countersink_diameter 5.501\n").r.error == HoleError::none);
  // countersink_angle: twice (at the second), a bad form, no value, not an angle, out of range
  CAD_CHECK(fails(read(with_angle("    countersink_angle 90deg\n    countersink_angle 82deg\n")), HoleError::countersink_angle, 8,
                  "countersink_angle"));
  CAD_CHECK(bad_angle("    countersink_angle\n"));
  CAD_CHECK(bad_angle("    countersink_angle 90deg 82deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle = 90deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle { }\n"));
  CAD_CHECK(bad_angle("    countersink_angle 90deg { }\n"));
  CAD_CHECK(bad_angle("    countersink_angle 90deg { depth 3 }\n"));
  CAD_CHECK(bad_angle("    countersink_angle nope\n"));
  CAD_CHECK(bad_angle("    countersink_angle 90\n"));    // a plain number: degrees or radians? refused
  CAD_CHECK(bad_angle("    countersink_angle 1.5\n"));
  CAD_CHECK(bad_angle("    countersink_angle 90mm\n"));
  CAD_CHECK(bad_angle("    countersink_angle 90deg * 90deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle a\n", "param a = 3mm"));
  CAD_CHECK(bad_angle("    countersink_angle 0deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle -90deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle 180deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle 270deg\n"));
  CAD_CHECK(bad_angle("    countersink_angle 4rad\n"));
  {  // the expression is named when there is one
    const Read x = read(with_angle("    countersink_angle 200deg\n"));
    CAD_CHECK(x.parsed && x.r.error == HoleError::countersink_angle && x.r.expr != 0u);
    const Read y = read(with_angle("    countersink_angle\n"));
    CAD_CHECK(y.parsed && y.r.error == HoleError::countersink_angle && y.r.expr == 0u);
  }
  // extra_counterbore: a countersunk hole with a counterbore statement — last
  CAD_CHECK(fails(read(with_angle("    counterbore_depth 3\n")), HoleError::extra_counterbore, 7, "counterbore_depth"));
  CAD_CHECK(fails(read(with_angle("    countersink_angle 500deg\n    counterbore_diameter 12\n")), HoleError::countersink_angle, 7,
                  "countersink_angle"));
  CAD_CHECK(fails(read(with_angle("    counterbore_depth 3\n    counterbore_diameter 12\n")), HoleError::extra_counterbore, 8,
                  "counterbore_diameter"));
}

CAD_TEST(extra_countersink) {
  // drilled and reamed: either statement, whatever it holds
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    countersink_diameter 9\n"), HoleError::extra_countersink, 6,
                  "countersink_diameter"));
  CAD_CHECK(fails(read("    type drilled\n    countersink_angle nope\n    diameter 5\n"), HoleError::extra_countersink, 5,
                  "countersink_angle"));
  CAD_CHECK(fails(read("    type reamed\n    diameter 5\n    countersink_angle 90deg\n"), HoleError::extra_countersink, 6,
                  "countersink_angle"));
  // both: the diameter statement is the one named, wherever it stands
  CAD_CHECK(fails(read("    type drilled\n    countersink_angle 90deg\n    countersink_diameter 9\n    diameter 5\n"),
                  HoleError::extra_countersink, 6, "countersink_diameter"));
  // two of one: the second
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    countersink_angle 90deg\n    countersink_angle 90deg\n"),
                  HoleError::extra_countersink, 7, "countersink_angle"));
  // after the kind's own checks
  CAD_CHECK(fails(read("    type drilled\n    diameter 0\n    countersink_diameter 9\n"), HoleError::diameter, 5, "diameter"));
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    counterbore_depth 2\n    countersink_diameter 9\n"),
                  HoleError::extra_counterbore, 6, "counterbore_depth"));
  // tapped
  CAD_CHECK(fails(read("    type tapped \"M5\"\n    countersink_diameter 9\n"), HoleError::extra_countersink, 5, "countersink_diameter"));
  CAD_CHECK(fails(read("    type tapped \"M5\"\n    diameter 5\n    countersink_diameter 9\n"), HoleError::extra_diameter, 5, "diameter"));
  CAD_CHECK(fails(read("    type tapped \"M5\"\n    counterbore_depth 2\n    countersink_angle 90deg\n"), HoleError::extra_counterbore, 5,
                  "counterbore_depth"));
  // counterbored
  const std::string cb = "    type counterbored\n    diameter 5.5\n    counterbore_diameter 10\n    counterbore_depth 5\n";
  CAD_CHECK(fails(read(cb + "    countersink_angle 90deg\n"), HoleError::extra_countersink, 8, "countersink_angle"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5.5\n    counterbore_diameter 5\n    counterbore_depth 5\n"
                       "    countersink_diameter 12\n"),
                  HoleError::counterbore_small, 6, "counterbore_diameter"));
  CAD_CHECK(read(cb).r.error == HoleError::none);
}

CAD_TEST(the_other_kinds_and_the_values) {
  for (const char* body : {"    type drilled\n    diameter 5\n", "    type reamed\n    diameter 6\n", "    type tapped \"M5\"\n",
                           "    type counterbored\n    diameter 5.5\n    counterbore_diameter 10\n    counterbore_depth 5\n"}) {
    const Read x = read(body);
    CAD_CHECK(x.parsed && x.r.error == HoleError::none && !(x.r.countersink_diameter > 0.0) && !(x.r.countersink_angle > 0.0) &&
              x.r.kind != HoleKind::countersunk);
  }
  CAD_CHECK(fails(read("    type spotfaced\n    diameter 5\n"), HoleError::unknown_type, 4, "type"));
  CAD_CHECK(fails(read("    type Countersunk\n    diameter 5\n"), HoleError::unknown_type, 4, "type"));
  CAD_CHECK(static_cast<int>(HoleKind::counterbored) == 3 && static_cast<int>(HoleKind::countersunk) == 4);
  CAD_CHECK(static_cast<int>(HoleError::extra_counterbore) == 10 && static_cast<int>(HoleError::countersink) == 11 &&
            static_cast<int>(HoleError::countersink_small) == 12 && static_cast<int>(HoleError::countersink_angle) == 13 &&
            static_cast<int>(HoleError::extra_countersink) == 14);
}
