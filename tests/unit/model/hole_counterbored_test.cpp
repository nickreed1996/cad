// hole_counterbored_test.cpp — acceptance tests for T-299: `type counterbored` in read_hole_type
// (cad/model/hole.hpp; SPEC §4.1, D-025).
//
//     op hole "m" { type counterbored; diameter 5.5; depth 20; counterbore_diameter 10; counterbore_depth 5 }
//
// - a counterbored hole: kind counterbored, the drill diameter from `diameter`, the counterbore's
//   two lengths in mm (expressions, parameters and inch files through op_length);
// - its errors, in order: bad_type, diameter, counterbore (either length missing, doubled or bad —
//   the diameter's first), counterbore_small (a counterbore not wider than the hole);
// - extra_counterbore: a drilled, reamed or tapped hole with either counterbore statement;
// - the other kinds are read as before and leave the counterbore fields 0.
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
         !(x.r.drill_diameter > 0.0) && !(x.r.drill_diameter < 0.0) && !(x.r.counterbore_diameter > 0.0) &&
         !(x.r.counterbore_depth > 0.0);
}

const char* const kGood =
    "    type counterbored\n    diameter 5.5\n    depth 20\n    counterbore_diameter 10\n    counterbore_depth 5\n";

}  // namespace

CAD_TEST(a_counterbored_hole) {
  {
    const Read x = read(kGood);
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.error == HoleError::none && x.r.kind == HoleKind::counterbored && x.r.thread == nullptr);
    CAD_CHECK(near(x.r.drill_diameter, 5.5) && near(x.r.counterbore_diameter, 10.0) && near(x.r.counterbore_depth, 5.0));
    CAD_CHECK(x.tree.statements[x.r.stmt].keyword == "type" && x.r.expr == 0u);
    CAD_CHECK(x.r.diameter.error == m::ArgError::none && near(x.r.diameter.mm, 5.5));
  }
  {  // the statements in any order; expressions and parameters
    const Read x = read("    counterbore_depth c / 2\n    counterbore_diameter c + 1mm\n    diameter 2 * 3\n    type counterbored\n",
                        "mm", "param c = 9mm");
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.error == HoleError::none && x.r.kind == HoleKind::counterbored);
    CAD_CHECK(near(x.r.drill_diameter, 6.0) && near(x.r.counterbore_diameter, 10.0) && near(x.r.counterbore_depth, 4.5));
  }
  {  // an inch file: every length in mm
    const Read x = read("    type counterbored\n    diameter 0.25\n    counterbore_diameter 0.5\n    counterbore_depth 10mm\n", "in");
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.error == HoleError::none);
    CAD_CHECK(near(x.r.drill_diameter, 6.35) && near(x.r.counterbore_diameter, 12.7) && near(x.r.counterbore_depth, 10.0));
  }
  {  // the counterbore may be deeper than it is wide, and only just wider than the hole
    const Read x = read("    type counterbored\n    diameter 5\n    counterbore_diameter 5.001\n    counterbore_depth 30\n");
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.error == HoleError::none && near(x.r.counterbore_diameter, 5.001) && near(x.r.counterbore_depth, 30.0));
  }
}

CAD_TEST(errors_in_order) {
  // bad_type: counterbored takes no argument
  CAD_CHECK(fails(read("    type counterbored 10\n    diameter 5\n    counterbore_diameter 10\n    counterbore_depth 5\n"),
                  HoleError::bad_type, 4, "type"));
  // diameter: missing (at the op, line 3), bad — before anything about the counterbore
  CAD_CHECK(fails(read("    type counterbored\n"), HoleError::diameter, 3, "op"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 0\n    counterbore_diameter 0\n"), HoleError::diameter, 5, "diameter"));
  // counterbore: its diameter missing (the op), doubled (the second), not positive; then its depth
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n"), HoleError::counterbore, 3, "op"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_depth 5\n"), HoleError::counterbore, 3, "op"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter 10\n    counterbore_diameter 11\n"
                       "    counterbore_depth 5\n"),
                  HoleError::counterbore, 7, "counterbore_diameter"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter -1\n    counterbore_depth 0\n"),
                  HoleError::counterbore, 6, "counterbore_diameter"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter 10\n"), HoleError::counterbore, 3, "op"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter 10\n    counterbore_depth 0\n"),
                  HoleError::counterbore, 7, "counterbore_depth"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter 10\n    counterbore_depth 2deg\n"),
                  HoleError::counterbore, 7, "counterbore_depth"));
  {  // the failing length's own result is handed back, with the expression to blame
    const Read x = read("    type counterbored\n    diameter 5\n    counterbore_diameter 10\n    counterbore_depth 0\n");
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.diameter.error == m::ArgError::not_positive && x.r.expr == x.r.diameter.expr && x.r.expr != 0u);
    CAD_CHECK(x.tree.exprs[x.r.expr].line == 7u);
    const Read y = read("    type counterbored\n    diameter 5\n    counterbore_diameter nope\n    counterbore_depth 1\n");
    CAD_REQUIRE(y.parsed);
    CAD_CHECK(y.r.error == HoleError::counterbore && y.r.diameter.error == m::ArgError::eval && y.tree.exprs[y.r.expr].line == 6u);
  }
  // counterbore_small: not wider than the hole — equal, and smaller; named at its diameter
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter 5\n    counterbore_depth 2\n"),
                  HoleError::counterbore_small, 6, "counterbore_diameter"));
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_depth 2\n    counterbore_diameter 4\n"),
                  HoleError::counterbore_small, 7, "counterbore_diameter"));
  {
    const Read x = read("    type counterbored\n    diameter 5\n    counterbore_diameter 4\n    counterbore_depth 2\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::counterbore_small && x.r.expr == 0u);
  }
  // a bad depth is reported before a small counterbore
  CAD_CHECK(fails(read("    type counterbored\n    diameter 5\n    counterbore_diameter 4\n    counterbore_depth 0\n"),
                  HoleError::counterbore, 7, "counterbore_depth"));
}

CAD_TEST(a_counterbore_on_another_kind) {
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    counterbore_diameter 10\n"), HoleError::extra_counterbore, 6,
                  "counterbore_diameter"));
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    counterbore_depth 3\n"), HoleError::extra_counterbore, 6,
                  "counterbore_depth"));
  CAD_CHECK(fails(read("    type reamed\n    counterbore_depth 3\n    diameter 5\n"), HoleError::extra_counterbore, 5,
                  "counterbore_depth"));
  CAD_CHECK(fails(read("    type tapped \"M5\"\n    counterbore_diameter 10\n"), HoleError::extra_counterbore, 5,
                  "counterbore_diameter"));
  // both: the diameter's statement is the one named, wherever it stands
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    counterbore_depth 3\n    counterbore_diameter 10\n"),
                  HoleError::extra_counterbore, 7, "counterbore_diameter"));
  // a doubled one: find_arg's statement (the second)
  CAD_CHECK(fails(read("    type drilled\n    diameter 5\n    counterbore_depth 3\n    counterbore_depth 4\n"),
                  HoleError::extra_counterbore, 7, "counterbore_depth"));
  // the kind's own errors come first
  CAD_CHECK(fails(read("    type drilled\n    counterbore_diameter 10\n"), HoleError::diameter, 3, "op"));
  CAD_CHECK(fails(read("    type tapped \"M5\"\n    diameter 5\n    counterbore_diameter 10\n"), HoleError::extra_diameter, 5,
                  "diameter"));
}

CAD_TEST(the_other_kinds_as_before) {
  {
    const Read x = read("    type drilled\n    diameter 5\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::none && x.r.kind == HoleKind::drilled && near(x.r.drill_diameter, 5.0));
    CAD_CHECK(!(x.r.counterbore_diameter > 0.0) && !(x.r.counterbore_depth > 0.0));
  }
  {
    const Read x = read("    type reamed\n    diameter 6.02\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::none && x.r.kind == HoleKind::reamed && near(x.r.drill_diameter, 6.02));
  }
  {
    const Read x = read("    type tapped \"M5\"\n");
    CAD_CHECK(x.parsed && x.r.error == HoleError::none && x.r.kind == HoleKind::tapped && near(x.r.drill_diameter, 4.2));
    CAD_CHECK(!(x.r.counterbore_diameter > 0.0) && !(x.r.counterbore_depth > 0.0));
  }
  CAD_CHECK(fails(read("    type countersunk\n    diameter 5\n"), HoleError::unknown_type, 4, "type"));
  CAD_CHECK(fails(read("    type Counterbored\n    diameter 5\n"), HoleError::unknown_type, 4, "type"));
  // The enumerators keep their values; the new ones follow.
  CAD_CHECK(static_cast<int>(HoleKind::reamed) == 2 && static_cast<int>(HoleKind::counterbored) == 3);
  CAD_CHECK(static_cast<int>(HoleError::extra_diameter) == 7 && static_cast<int>(HoleError::counterbore) == 8 &&
            static_cast<int>(HoleError::counterbore_small) == 9 && static_cast<int>(HoleError::extra_counterbore) == 10);
}
