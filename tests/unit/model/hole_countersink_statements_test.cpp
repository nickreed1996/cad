// hole_countersink_statements_test.cpp — acceptance tests for T-305: an `op hole` block takes the
// two countersink statements of D-026 (cad/model/op_statements.hpp), and the four hole errors that
// go with them print by name (cad/model/error_names.hpp).
//
// - op_takes: a hole takes countersink_diameter and countersink_angle, exactly spelled; no other
//   kind with a runner does; the hole's other keywords are as they were;
// - the build no longer stops at them, and still stops at a near miss;
// - error_name(HoleError): values 11 to 14 are countersink, countersink_small, countersink_angle
//   and extra_countersink; the first eleven are unchanged; 15 on is "unknown".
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

CAD_TEST(a_hole_takes_the_countersink_statements) {
  CAD_CHECK(m::op_takes(OpKind::hole, "countersink_diameter") && m::op_takes(OpKind::hole, "countersink_angle"));
  // Exactly spelled.
  for (const char* k : {"countersink", "countersink_", "Countersink_angle", "countersink_Diameter", "countersink_angle ",
                        " countersink_angle", "countersink_diameters", "countersink_radius", "csink_diameter",
                        "countersink angle", "countersinkangle", "countersink_depth", "countersunk_diameter", ""})
    CAD_CHECK(!m::op_takes(OpKind::hole, k));
  // The hole's other keywords, and what it never took.
  for (const char* k : {"setup", "type", "diameter", "depth", "counterbore_diameter", "counterbore_depth", "pattern", "skip", "was"})
    CAD_CHECK(m::op_takes(OpKind::hole, k));
  for (const char* k : {"profile", "corner_radius", "height", "plane", "offset", "axis"}) CAD_CHECK(!m::op_takes(OpKind::hole, k));
  // No other kind with a runner takes them.
  for (const OpKind kind : {OpKind::face_mill, OpKind::pocket, OpKind::extrude, OpKind::contour, OpKind::revolve}) {
    CAD_CHECK(!m::op_takes(kind, "countersink_diameter") && !m::op_takes(kind, "countersink_angle"));
    CAD_CHECK(m::op_takes(kind, "was"));
  }
  CAD_CHECK(m::op_takes(OpKind::pocket, "corner_radius") && m::op_takes(OpKind::face_mill, "depth") &&
            m::op_takes(OpKind::extrude, "height") && m::op_takes(OpKind::revolve, "axis"));
  // A kind with no runner still takes anything.
  CAD_CHECK(m::op_takes(OpKind::sweep, "countersink_angle") && m::op_takes(OpKind::loft, "anything"));
}

CAD_TEST(the_build_no_longer_stops_at_them) {
  {  // each alone, both, in either order, before and after the type
    for (const char* lines : {"    type drilled\n    diameter 5.5\n    countersink_diameter 10.4\n",
                              "    type drilled\n    diameter 5.5\n    countersink_angle 90deg\n",
                              "    countersink_angle 90deg\n    countersink_diameter 10.4\n    type drilled\n    diameter 5.5\n",
                              "    type countersunk\n    diameter 5.5\n    countersink_diameter 10.4\n    countersink_angle 82deg\n"}) {
      const Built b = build(lines);
      CAD_REQUIRE(b.parsed);
      CAD_CHECK(b.r.error != m::BuildError::statement);
    }
  }
  // A near miss is still an unknown statement, at its own line; so is one after a good one.
  CAD_CHECK(stops_at(build("    type drilled\n    diameter 5.5\n    countersink 10.4\n"), 8u));
  CAD_CHECK(stops_at(build("    countersink_radius 4\n    type drilled\n    diameter 5.5\n"), 6u));
  CAD_CHECK(stops_at(build("    type drilled\n    countersink_diameter 10.4\n    countersink_angle 90deg\n    countersink_depth 2\n    diameter 5.5\n"), 9u));
  CAD_CHECK(stops_at(build("    type drilled\n    diameter 5.5\n    corner_radius 1\n"), 8u));
  // In a pocket they are unknown statements.
  {
    Built b;
    std::vector<l::Diagnostic> d;
    const std::string src =
        "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
        "  op pocket \"k\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    countersink_angle 90deg\n    depth 8\n  }\n}\n";
    b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
    if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
    CAD_CHECK(stops_at(b, 8u));
  }
}

CAD_TEST(the_hole_error_names) {
  using E = m::HoleError;
  const std::string_view want[] = {"none", "missing_type", "duplicate_type", "bad_type", "unknown_type", "unknown_thread",
                                   "diameter", "extra_diameter", "counterbore", "counterbore_small", "extra_counterbore",
                                   "countersink", "countersink_small", "countersink_angle", "extra_countersink"};
  for (std::uint8_t i = 0; i < 15u; ++i) CAD_CHECK(m::error_name(static_cast<E>(i)) == want[i]);
  for (const int i : {100, 255}) CAD_CHECK(m::error_name(static_cast<E>(i)) == "unknown");  // 15 on: later tasks' values
  // The other tables are untouched.
  CAD_CHECK(m::error_name(m::RunError::hole_type) == "hole_type" && m::error_name(m::ArgError::not_positive) == "not_positive");
}
