// hole_statements_test.cpp — acceptance tests for T-301: an `op hole` block takes the two
// counterbore statements of D-025 (cad/model/op_statements.hpp), and the three hole errors that
// go with them print by name (cad/model/error_names.hpp).
//
// - op_takes: a hole takes counterbore_diameter and counterbore_depth, exactly spelled; no other
//   kind with a runner does; the hole's other keywords are as they were;
// - unknown_statement and the build no longer stop at them, and still stop at a near miss;
// - error_name(HoleError): values 8, 9 and 10 are counterbore, counterbore_small and
//   extra_counterbore; the first eight are unchanged; 15 on is "unknown" (11 to 14 are T-305's).
#include "cad/model/op_statements.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_list.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::OpKind;

namespace {

// A plate with one hole op; `lines` go inside the op block, the first on line 6.
std::string part(std::string_view lines) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  op hole \"h\" {\n" + std::string(lines) +
         "    setup top\n    depth 10\n    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
}

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(std::string_view lines) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(part(lines)), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

// The build stopped at an unknown statement on this line.
bool stops_at(const Built& b, std::uint32_t line) {
  return b.parsed && b.r.error == m::BuildError::statement && b.r.stmt < b.tree.statements.size() &&
         b.tree.statements[b.r.stmt].line == line;
}

}  // namespace

CAD_TEST(a_hole_takes_the_counterbore_statements) {
  CAD_CHECK(m::op_takes(OpKind::hole, "counterbore_diameter") && m::op_takes(OpKind::hole, "counterbore_depth"));
  // Exactly spelled.
  for (const char* k : {"counterbore", "counterbore_", "Counterbore_depth", "counterbore_Diameter", "counterbore_depth ",
                        " counterbore_depth", "counterbore_diameters", "counterbore_radius", "cbore_diameter",
                        "counterbore depth", "counterboredepth", "counterbore_height", ""})
    CAD_CHECK(!m::op_takes(OpKind::hole, k));
  // The hole's other keywords, and what it never took.
  for (const char* k : {"setup", "type", "diameter", "depth", "pattern", "skip", "was"}) CAD_CHECK(m::op_takes(OpKind::hole, k));
  for (const char* k : {"profile", "corner_radius", "height", "plane", "offset", "axis"}) CAD_CHECK(!m::op_takes(OpKind::hole, k));
  // No other kind with a runner takes them.
  for (const OpKind kind : {OpKind::face_mill, OpKind::pocket, OpKind::extrude, OpKind::contour, OpKind::revolve}) {
    CAD_CHECK(!m::op_takes(kind, "counterbore_diameter") && !m::op_takes(kind, "counterbore_depth"));
    CAD_CHECK(m::op_takes(kind, "was"));
  }
  CAD_CHECK(m::op_takes(OpKind::pocket, "corner_radius") && m::op_takes(OpKind::face_mill, "depth") &&
            m::op_takes(OpKind::extrude, "height") && m::op_takes(OpKind::revolve, "axis"));
  // A kind with no runner still takes anything.
  CAD_CHECK(m::op_takes(OpKind::sweep, "counterbore_depth") && m::op_takes(OpKind::loft, "anything"));
}

CAD_TEST(the_build_no_longer_stops_at_them) {
  {  // each alone, both, in either order, before and after the type
    for (const char* lines : {"    type drilled\n    diameter 5.5\n    counterbore_diameter 9.5\n",
                              "    type drilled\n    diameter 5.5\n    counterbore_depth 5.5\n",
                              "    counterbore_depth 5.5\n    counterbore_diameter 9.5\n    type drilled\n    diameter 5.5\n",
                              "    type counterbored\n    diameter 5.5\n    counterbore_diameter 9.5\n    counterbore_depth 5.5\n"}) {
      const Built b = build(lines);
      CAD_REQUIRE(b.parsed);
      CAD_CHECK(b.r.error != m::BuildError::statement);
    }
  }
  // A near miss is still an unknown statement, at its own line; so is one after a good one.
  CAD_CHECK(stops_at(build("    type drilled\n    diameter 5.5\n    counterbore 9.5\n"), 8u));
  CAD_CHECK(stops_at(build("    counterbore_radius 4\n    type drilled\n    diameter 5.5\n"), 6u));
  CAD_CHECK(stops_at(build("    type drilled\n    counterbore_diameter 9.5\n    counterbore_depth 5.5\n    counterbore_angle 90\n    diameter 5.5\n"), 9u));
  CAD_CHECK(stops_at(build("    type drilled\n    diameter 5.5\n    corner_radius 1\n"), 8u));
  // In a pocket they are unknown statements.
  {
    Built b;
    std::vector<l::Diagnostic> d;
    const std::string src =
        "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
        "  op pocket \"k\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    counterbore_depth 2\n    depth 8\n  }\n}\n";
    b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
    if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
    CAD_CHECK(stops_at(b, 8u));
  }
}

CAD_TEST(the_hole_error_names) {
  using E = m::HoleError;
  const std::string_view want[] = {"none", "missing_type", "duplicate_type", "bad_type", "unknown_type", "unknown_thread",
                                   "diameter", "extra_diameter", "counterbore", "counterbore_small", "extra_counterbore"};
  for (std::uint8_t i = 0; i < 11u; ++i) CAD_CHECK(m::error_name(static_cast<E>(i)) == want[i]);
  for (const int i : {100, 255}) CAD_CHECK(m::error_name(static_cast<E>(i)) == "unknown");  // 15 on: later tasks' values
  // The other tables are untouched.
  CAD_CHECK(m::error_name(m::RunError::hole_type) == "hole_type" && m::error_name(m::ArgError::not_positive) == "not_positive");
}
