// hole_drill_size_test.cpp — acceptance tests for T-243: hole_results (cad/check/holes.hpp) reports a
// drilled hole's diameter against the standard drill sizes (standard_drill, T-234; SPEC §5.4
// "standard thread and drill sizes only").
//
// - a drilled hole gives its depth ratio result and then a "drill_size" result: measured the
//   diameter, required the nearest standard size, ok when the diameter is one, note the series;
// - metric, inch (written in inches or in millimetres) and a size in neither;
// - a pattern's result names every bore; a tapped hole has no drill_size result (its drill comes
//   from the thread table); a hole that cannot be read has none.
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace ck = cad::check;
using Names = std::vector<std::string>;

namespace {

std::vector<ck::CheckResult> results(std::string_view body, std::string_view units = "mm") {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n  param d = 8mm\n" + std::string(body) + "}\n";
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  const m::ParamsResult params = m::collect_params(tree, tree.root);
  const m::FileUnits u = m::file_units(tree, tree.root);
  const m::OpsResult ops = m::collect_ops(tree, tree.root);
  if (params.error != m::ParamError::none || u.error != m::UnitsError::none || ops.error != m::OpsError::none) return {};
  return ck::hole_results(tree, ops.ops, params.params, u.factor, ck::RuleSet{});
}

std::string hole(std::string_view name, std::string_view diameter) {
  return "  op hole \"" + std::string(name) + "\" {\n    type drilled\n    diameter " + std::string(diameter) +
         "\n    depth 3\n  }\n";
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

bool size_is(const ck::CheckResult& r, double measured, double required, bool ok, std::string_view note) {
  return r.rule == "drill_size" && near(r.measured, measured) && near(r.required, required) && r.ok == ok && r.note == note;
}

}  // namespace

CAD_TEST(metric_inch_and_neither) {
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "5"));
    CAD_REQUIRE(r.size() == 2u);
    // The depth ratio first, as before, then the size.
    CAD_CHECK(r[0].rule == "drill_depth_ratio" && near(r[0].measured, 0.6) && r[0].ok);
    CAD_CHECK(size_is(r[1], 5.0, 5.0, true, "metric") && r[1].entities == Names{"a.bore"});
  }
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "3.3") + hole("b", "d") + hole("c", "13.5"));
    CAD_REQUIRE(r.size() == 6u);
    CAD_CHECK(size_is(r[1], 3.3, 3.3, true, "metric") && size_is(r[3], 8.0, 8.0, true, "metric") &&
              size_is(r[5], 13.5, 13.5, true, "metric"));
    CAD_CHECK(r[0].rule == "drill_depth_ratio" && r[2].rule == "drill_depth_ratio" && r[4].rule == "drill_depth_ratio");
    CAD_CHECK(r[3].entities == Names{"b.bore"} && r[2].entities == Names{"b.bore"});
  }
  // Inch sizes: in millimetres, as a length in inches, and in a file whose unit is the inch.
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "6.35") + hole("b", "0.25in") + hole("c", "3.175"));
    CAD_REQUIRE(r.size() == 6u);
    CAD_CHECK(size_is(r[1], 6.35, 6.35, true, "inch") && size_is(r[3], 6.35, 6.35, true, "inch") &&
              size_is(r[5], 3.175, 3.175, true, "inch"));
    const std::vector<ck::CheckResult> in = results(hole("a", "0.125") + hole("b", "0.5"), "in");
    CAD_REQUIRE(in.size() == 4u);
    // 1/2 in is 12.7 mm, which the metric series has too: metric is the one named.
    CAD_CHECK(size_is(in[1], 3.175, 3.175, true, "inch") && size_is(in[3], 12.7, 12.7, true, "metric"));
  }
  // Not a standard size: fails, and `required` is the nearest one.
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "6.04") + hole("b", "3.18") + hole("c", "13.2") + hole("e", "30"));
    CAD_REQUIRE(r.size() == 8u);
    CAD_CHECK(size_is(r[1], 6.04, 6.0, false, "not standard") && size_is(r[3], 3.18, 3.175, false, "not standard"));
    CAD_CHECK(size_is(r[5], 13.2, 13.0, false, "not standard") && size_is(r[7], 30.0, 25.0, false, "not standard"));
    // The depth ratio is judged on its own.
    CAD_CHECK(r[0].ok && r[6].ok);
  }
}

CAD_TEST(patterns_tapped_and_unreadable) {
  const std::vector<ck::CheckResult> r = results(
      "  op hole \"m[3..5]\" {\n    type drilled\n    diameter 4.2\n    depth 10\n"
      "    pattern grid(origin: (10, 10), pitch: (10, 10), count: (3, 1))\n  }\n"
      "  op hole \"t\" {\n    type tapped \"M5x0.8\"\n    depth 10\n  }\n"
      "  op hole \"no_depth\" {\n    type drilled\n    diameter 3\n  }\n"
      "  op hole \"no_diameter\" {\n    type drilled\n    depth 3\n  }\n"
      "  op pocket \"p\" {\n    depth 3\n  }\n" +
      hole("last", "6.1"));
  CAD_REQUIRE(r.size() == 5u);
  // One drill_size result for the op, naming every bore like the ratio result before it.
  CAD_CHECK(r[0].rule == "drill_depth_ratio" && r[0].entities == Names({"m[3].bore", "m[4].bore", "m[5].bore"}));
  CAD_CHECK(size_is(r[1], 4.2, 4.2, true, "metric") && r[1].entities == Names({"m[3].bore", "m[4].bore", "m[5].bore"}));
  // The tapped hole: its ratio only.
  CAD_CHECK(r[2].rule == "tap_depth_ratio" && r[2].entities == Names{"t.bore"});
  CAD_CHECK(r[3].rule == "drill_depth_ratio" && size_is(r[4], 6.1, 6.1, true, "metric") && r[4].entities == Names{"last.bore"});
}
