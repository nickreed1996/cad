// hole_test.cpp — acceptance tests for T-134: read_hole_type and the thread table in
// cad/model/hole.hpp.
//
// - bracket: `type tapped "M5x0.8"` gives a tapped hole with the 4.2 mm tap drill;
// - the table: every row's tap drill is major - pitch, names are unique, coarse names map to the
//   coarse rows, lookups are exact;
// - drilled holes: the diameter through op_length (expressions, parameters, inch files);
// - errors in order, with the statement and expression they name.
#include "cad/model/hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::HoleError;
using m::HoleKind;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return !(a < b) && !(b < a); }

m::HoleSpec run(const l::SyntaxTree& t, l::StmtId op) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_hole_type(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

// part p { units <units> / [params] / op hole "h" { <body lines> } }: the op is statement 2 (or 3 with
// a params line), its body statements follow in order.
std::string src_of(std::string_view body, std::string_view units = "mm", std::string_view params = "") {
  std::string s = "part p {\n  units " + std::string(units) + "\n";
  if (!params.empty()) s += "  " + std::string(params) + "\n";
  s += "  op hole \"h\" {\n" + std::string(body) + "  }\n}\n";
  return s;
}

bool fails(const std::string& src, l::StmtId op, HoleError e, l::StmtId stmt, std::uint32_t line = 0, std::uint32_t col = 0) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::HoleSpec r = run(t, op);
  if (r.error != e || r.stmt != stmt || r.thread != nullptr || !same(r.drill_diameter, 0.0)) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

}  // namespace

CAD_TEST(bracket) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"
      "  units mm\n"
      "  op hole \"mount[1..4]\" {\n"
      "    setup top\n"
      "    type tapped \"M5x0.8\"\n"
      "    depth 10\n"
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::HoleSpec h = run(t, 2);
  CAD_CHECK(h.error == HoleError::none && h.kind == HoleKind::tapped && h.stmt == 4u && h.expr == 0u);
  CAD_REQUIRE(h.thread != nullptr);
  CAD_CHECK(h.thread->name == "M5x0.8" && same(h.thread->major, 5.0) && same(h.thread->pitch, 0.8));
  CAD_CHECK(same(h.drill_diameter, 4.2) && same(h.thread->tap_drill, 4.2));
  CAD_CHECK(h.diameter.error == m::ArgError::none && same(h.diameter.mm, 0.0));
  // The coarse shorthand finds the same row.
  const l::SyntaxTree c = parse(src_of("    type tapped \"M5\"\n"));
  const m::HoleSpec hc = run(c, 2);
  CAD_CHECK(hc.error == HoleError::none && hc.thread == h.thread);
}

CAD_TEST(table) {
  CAD_CHECK(m::kMetricThreads.size() == 21u);
  std::size_t coarse = 0;
  for (std::size_t i = 0; i < m::kMetricThreads.size(); ++i) {
    const m::ThreadSpec& r = m::kMetricThreads[i];
    // The usual tap drill is major - pitch, rounded to a stock drill size (M8: 6.8, M12: 10.2).
    CAD_CHECK(std::fabs(r.tap_drill - (r.major - r.pitch)) <= 0.0500001 && r.tap_drill < r.major);
    CAD_CHECK(r.name.substr(0, 1) == "M" && r.name.find('x') != std::string_view::npos);
    CAD_CHECK(m::find_thread(r.name) == &r);
    if (!r.coarse_name.empty()) {
      ++coarse;
      CAD_CHECK(m::find_thread(r.coarse_name) == &r);
      CAD_CHECK(r.name.substr(0, r.coarse_name.size() + 1) == std::string(r.coarse_name) + "x");
    }
    for (std::size_t j = 0; j < i; ++j) CAD_CHECK(m::kMetricThreads[j].name != r.name);
  }
  CAD_CHECK(coarse == 13u);
  auto tap = [](std::string_view n) { const m::ThreadSpec* r = m::find_thread(n); return r ? r->tap_drill : -1.0; };
  auto pitch = [](std::string_view n) { const m::ThreadSpec* r = m::find_thread(n); return r ? r->pitch : -1.0; };
  CAD_CHECK(same(tap("M6x1"), 5.0) && same(tap("M8"), 6.8) && same(tap("M12"), 10.2) && same(pitch("M12"), 1.75));
  CAD_CHECK(same(tap("M12x1.25"), 10.75) && same(tap("M1.6"), 1.25) && same(tap("M24x2"), 22.0) && same(tap("M8x1"), 7.0));
  // Exact text only: no spaces, case, trailing zeros, unknown sizes or partial names.
  for (const char* bad : {"", "M5x0.80", "m5x0.8", "M5 x0.8", "M5x", "M7", "M8x1.5", "5", "M", "M5x0.8 ", "M10x1.0"})
    CAD_CHECK(m::find_thread(bad) == nullptr);
}

CAD_TEST(drilled) {
  {
    const l::SyntaxTree t = parse(src_of("    type drilled\n    diameter 6.6\n"));
    const m::HoleSpec h = run(t, 2);
    CAD_CHECK(h.error == HoleError::none && h.kind == HoleKind::drilled && h.thread == nullptr && h.stmt == 3u);
    CAD_CHECK(same(h.drill_diameter, 6.6) && h.diameter.error == m::ArgError::none && h.diameter.stmt == 4u);
  }
  {
    // The diameter statement first, an expression with a parameter.
    const l::SyntaxTree t = parse(src_of("    diameter d + 0.5mm\n    type drilled\n", "mm", "param d = 6mm"));
    const m::HoleSpec h = run(t, 3);
    CAD_CHECK(h.error == HoleError::none && same(h.drill_diameter, 6.5) && h.stmt == 5u && h.diameter.stmt == 4u);
  }
  {
    // An inch file: a plain 0.25 is a quarter inch.
    const l::SyntaxTree t = parse(src_of("    type drilled\n    diameter 0.25\n", "in"));
    const m::HoleSpec h = run(t, 2);
    CAD_CHECK(h.error == HoleError::none && same(h.drill_diameter, 6.35));
  }
}

CAD_TEST(errors) {
  // The type statement.
  CAD_CHECK(fails(src_of("    depth 10\n"), 2, HoleError::missing_type, 2));
  CAD_CHECK(fails(src_of("    type drilled\n    diameter 5\n    type drilled\n"), 2, HoleError::duplicate_type, 5));
  CAD_CHECK(fails(src_of("    type\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type \"tapped\" \"M5\"\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type = drilled\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type drilled {\n    }\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type drilled 5\n    diameter 5\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type tapped\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type tapped M5\n"), 2, HoleError::bad_type, 3));
  CAD_CHECK(fails(src_of("    type tapped \"M5\" \"M6\"\n"), 2, HoleError::bad_type, 3));
  // Unknown kinds and threads (expr = the name or the string).
  CAD_CHECK(fails(src_of("    type reamed\n"), 2, HoleError::unknown_type, 3, 4, 10));
  CAD_CHECK(fails(src_of("    type Drilled\n"), 2, HoleError::unknown_type, 3, 4, 10));
  CAD_CHECK(fails(src_of("    type tapped \"M7\"\n"), 2, HoleError::unknown_thread, 3, 4, 17));
  CAD_CHECK(fails(src_of("    type tapped \"M5x0.75\"\n"), 2, HoleError::unknown_thread, 3, 4, 17));
  // Drilled: the diameter's own error, carried (stmt and expr as op_length gives them).
  {
    const l::SyntaxTree t = parse(src_of("    type drilled\n"));
    const m::HoleSpec h = run(t, 2);
    CAD_CHECK(h.error == HoleError::diameter && h.diameter.error == m::ArgError::missing && h.stmt == 2u && h.expr == 0u);
    CAD_CHECK(same(h.drill_diameter, 0.0) && h.thread == nullptr);
  }
  {
    const l::SyntaxTree t = parse(src_of("    type drilled\n    diameter -2\n"));
    const m::HoleSpec h = run(t, 2);
    CAD_CHECK(h.error == HoleError::diameter && h.diameter.error == m::ArgError::not_positive && h.stmt == 4u);
    CAD_CHECK(h.expr < t.exprs.size() && t.exprs[h.expr].line == 5u && t.exprs[h.expr].column == 14u);
    CAD_CHECK(same(h.drill_diameter, 0.0));
  }
  {
    const l::SyntaxTree t = parse(src_of("    type drilled\n    diameter 5deg\n"));
    CAD_CHECK(run(t, 2).error == HoleError::diameter && run(t, 2).diameter.error == m::ArgError::not_length);
  }
  {
    const l::SyntaxTree t = parse(src_of("    type drilled\n    diameter 5\n    diameter 6\n"));
    const m::HoleSpec h = run(t, 2);
    CAD_CHECK(h.error == HoleError::diameter && h.diameter.error == m::ArgError::duplicate && h.stmt == 5u);
  }
  // Tapped: a diameter statement is not allowed (the thread fixes the drill), first or second.
  CAD_CHECK(fails(src_of("    type tapped \"M5x0.8\"\n    diameter 4.2\n"), 2, HoleError::extra_diameter, 4));
  CAD_CHECK(fails(src_of("    diameter 4.2\n    type tapped \"M5x0.8\"\n"), 2, HoleError::extra_diameter, 3));
  // Two diameter statements: still extra (stmt = the second, as find_arg reports a duplicate).
  CAD_CHECK(fails(src_of("    type tapped \"M5x0.8\"\n    diameter 4\n    diameter 4.2\n"), 2, HoleError::extra_diameter, 5));
  // An unknown thread is reported before a stray diameter.
  CAD_CHECK(fails(src_of("    diameter 4.2\n    type tapped \"M7\"\n"), 2, HoleError::unknown_thread, 4, 5, 17));
  // Only direct children of the op count.
  CAD_CHECK(fails(src_of("    group {\n      type drilled\n    }\n"), 2, HoleError::missing_type, 2));
}
