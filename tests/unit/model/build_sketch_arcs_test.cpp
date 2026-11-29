// build_sketch_arcs_test.cpp — acceptance tests for T-391: the build takes the sketch statements
// `arc`, `radius` and `tangent` (cad/model/op_statements.hpp, run_sketch.hpp, build_report.hpp;
// D-055).
//
// - the three keywords are statements of a sketch;
// - the reader's four new refusals get their SketchError numbers (25 to 28) and names;
// - a slot drawn with arcs, tangents and a radius solves in the build and changes nothing in the part;
// - the new refusals and a contradiction stop the build at the sketch, by name;
// - a pocket that uses the slot with a corner_radius is refused at its profile as sketch_arc (D-055
//   point 9, D-056).
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/model/sketch_constraints.hpp"
#include "cad/model/sketch_solved.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using SE = m::SketchError;
using CE = m::SketchConstraintsError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty();
}

std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" +
         std::string(rest) + "}\n";
}

// A slot drawn roughly: points on lines 6 to 11, elements on 12 to 15 (e1 line a b, e2 arc b c m,
// e3 line c d, e4 arc d a n), `rule` from line 16.
std::string slot(std::string_view rule) {
  return "  op sketch \"s\" {\n    point a(11, 10)\n    point b(49, 11)\n    point c(51, 29)\n    point d(9, 31)\n"
         "    point m(53, 19)\n    point n(8, 21)\n"
         "    line a b\n    arc b c m\n    line c d\n    arc d a n\n" +
         std::string(rule) + "  }\n";
}

const char* const kSlotRule =
    "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
    "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n";

const char* const kHole =
    "  op pocket \"r\" {\n    setup top\n    profile rect(center: (80, 30), size: (10, 10))\n    depth 2\n  }\n";

bool refused(const Built& b, std::uint8_t e, std::uint32_t line, std::string_view message) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == 0u && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == e && b.tree.statements[b.r.run.stmt].line == line && m::build_message(b.tree, b.r) == message;
}

}  // namespace

CAD_TEST(statements_of_a_sketch) {
  for (const char* k : {"arc", "radius", "tangent", "parallel", "angle", "point", "line", "fix", "distance", "was"})
    CAD_CHECK(m::op_takes(m::OpKind::sketch, k));
  for (const char* k : {"Arc", "arcs", "circle", "radii", "tangents", "symmetric", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::sketch, k));
  // Other ops do not take them; `radius` stays a fillet's.
  for (const m::OpKind o : {m::OpKind::pocket, m::OpKind::hole, m::OpKind::slot})
    for (const char* k : {"arc", "radius", "tangent"}) CAD_CHECK(!m::op_takes(o, k));
  CAD_CHECK(m::op_takes(m::OpKind::fillet, "radius") && !m::op_takes(m::OpKind::fillet, "arc") &&
            !m::op_takes(m::OpKind::fillet, "tangent"));
}

CAD_TEST(the_numbers_and_names) {
  CAD_CHECK(static_cast<int>(SE::not_a_line) == 25 && static_cast<int>(SE::not_an_arc) == 26 &&
            static_cast<int>(SE::not_touching) == 27 && static_cast<int>(SE::same_center) == 28);
  CAD_CHECK(static_cast<int>(SE::zero_lines) == 24 && static_cast<int>(SE::not_converged) == 21);
  m::SolvedSketch s;
  s.error = m::SolvedSketchError::constraints;
  s.constraints_error = CE::not_a_line;
  CAD_CHECK(m::sketch_error_value(s) == 25u);
  s.constraints_error = CE::not_an_arc;
  CAD_CHECK(m::sketch_error_value(s) == 26u);
  s.constraints_error = CE::not_touching;
  CAD_CHECK(m::sketch_error_value(s) == 27u);
  s.constraints_error = CE::same_center;
  CAD_CHECK(m::sketch_error_value(s) == 28u);
  s.constraints_error = CE::zero_lines;
  CAD_CHECK(m::sketch_error_value(s) == 24u);

  CAD_CHECK(m::detail::sketch_error_name(25) == "not_a_line" && m::detail::sketch_error_name(26) == "not_an_arc" &&
            m::detail::sketch_error_name(27) == "not_touching" && m::detail::sketch_error_name(28) == "same_center");
  CAD_CHECK(m::detail::sketch_error_name(24) == "zero_lines" && m::detail::sketch_error_name(19) == "same_line");
  for (const int gap : {8, 9, 10, 29, 30, 255})
    CAD_CHECK(m::detail::sketch_error_name(static_cast<std::uint8_t>(gap)) == "unknown");
}

CAD_TEST(a_slot_builds) {
  // The sketch solves in the build and changes nothing: the part is the same with and without it.
  const Built with = build(block(slot(kSlotRule) + kHole));
  const Built without = build(block(kHole));
  CAD_REQUIRE(ok(with) && ok(without));
  CAD_CHECK(with.r.state.names == without.r.state.names &&
            with.r.state.body.faces.size() == without.r.state.body.faces.size());
}

CAD_TEST(refused_by_name) {
  CAD_CHECK(refused(build(block(slot("    horizontal e2\n"))), static_cast<std::uint8_t>(SE::not_a_line), 16,
                    "op \"s\": op: not_a_line"));
  CAD_CHECK(refused(build(block(slot("    radius e1 5\n"))), static_cast<std::uint8_t>(SE::not_an_arc), 16,
                    "op \"s\": op: not_an_arc"));
  CAD_CHECK(refused(build(block(slot("    tangent e1 e3\n"))), static_cast<std::uint8_t>(SE::not_an_arc), 16,
                    "op \"s\": op: not_an_arc"));
  CAD_CHECK(refused(build(block(slot("    tangent e2 e4\n"))), static_cast<std::uint8_t>(SE::not_touching), 16,
                    "op \"s\": op: not_touching"));
  CAD_CHECK(refused(build(block(slot("    point q(60, 19)\n    arc c q m\n    tangent e2 e5\n"))),
                    static_cast<std::uint8_t>(SE::same_center), 18, "op \"s\": op: same_center"));
  // An arc of the wrong form is the points reader's bad_form, so `arc` reaches the reader.
  CAD_CHECK(refused(build(block(slot("    arc a b\n"))), static_cast<std::uint8_t>(SE::point_form), 16,
                    "op \"s\": op: point_form"));
  // A radius too small for the fixed ends: the solve cannot meet it.
  const Built c = build(block(slot("    fix b\n    fix c\n    radius e2 5\n")));
  CAD_CHECK(c.parsed && c.r.error == m::BuildError::op && c.r.run.op_error == static_cast<std::uint8_t>(SE::not_converged) &&
            m::build_message(c.tree, c.r) == "op \"s\": op: not_converged");
}

CAD_TEST(a_pocket_of_the_slot_is_refused) {
  // With corner_radius: the pocket of the slot itself is T-401's, and a corner_radius stays refused
  // with arcs (D-056), so this holds before and after it.
  const Built b = build(block(slot(kSlotRule) + "  op pocket \"win\" {\n    setup top\n    profile sketch(s)\n    depth 5\n    corner_radius 2\n  }\n"));
  CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::profile &&
            b.r.run.profile == m::ProfileError::sketch_arc && b.tree.statements[b.r.run.stmt].keyword == "profile" &&
            m::build_message(b.tree, b.r) == "op \"win\": profile: sketch_arc");
}
