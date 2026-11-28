// build_sketch_lines_test.cpp — acceptance tests for T-385: the build takes the sketch statements
// `parallel`, `perpendicular`, `equal` and `angle` (cad/model/op_statements.hpp, run_sketch.hpp,
// build_report.hpp; D-054).
//
// - the four keywords are statements of a sketch;
// - the reader's four new refusals get their SketchError numbers (19, 22, 23, 24) and names;
// - a sketch drawn with the new constraints solves in the build and its profile is the polygon it
//   says: a rhombus by `equal` and `angle`, a rectangle by `perpendicular`;
// - the new refusals and a contradiction stop the build at the sketch, by name.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/model/sketch_constraints.hpp"
#include "cad/model/sketch_solved.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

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
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

double volume(const Built& b) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b.r.state.body);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

bool same_part(const Built& a, const Built& b) {
  return a.r.state.names == b.r.state.names && a.r.state.body.faces.size() == b.r.state.body.faces.size() &&
         a.r.state.body.vertices.size() == b.r.state.body.vertices.size() && std::fabs(volume(a) - volume(b)) < 1e-4 &&
         volume(a) > 0.0;
}

std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" +
         std::string(rest) + "}\n";
}

std::string pocket(std::string_view profile) {
  return "  op pocket \"win\" {\n    setup top\n    profile " + std::string(profile) + "\n    depth 5\n  }\n";
}

// Four points drawn roughly and the four lines of a closed loop a b c d; `rule` constrains them.
// The sketch statement is on line 5, its points on 6 to 9, its lines on 10 to 13, `rule` from 14.
std::string quad(std::string_view rule) {
  return "  op sketch \"s\" {\n    point a(10, 10)\n    point b(52, 11)\n    point c(68, 43)\n    point d(29, 42)\n"
         "    line a b\n    line b c\n    line c d\n    line d a\n" +
         std::string(rule) + "  }\n";
}

// A rhombus with sides 40 and an angle of 60 degrees at a: (10, 10), (50, 10), (70, 10 + 40 sin 60), (30, ...).
const char* const kRhombus =
    "    fix a\n    horizontal e1\n    distance e1 40\n    parallel e1 e3\n    parallel e2 e4\n    equal e1 e2\n"
    "    angle e1 e2 60deg\n";
const char* const kRhombusPolygon =
    "polygon((10, 10), (50, 10), (70, 44.641016151377546), (30, 44.641016151377546))";

// A rectangle 40 x 30 from (10, 10) by right angles.
const char* const kRect =
    "    fix a\n    horizontal e1\n    perpendicular e1 e2\n    perpendicular e2 e3\n    perpendicular e3 e4\n"
    "    distance e1 40\n    distance e2 30\n";
const char* const kRectPolygon = "polygon((10, 10), (50, 10), (50, 40), (10, 40))";

bool refused(const Built& b, std::uint8_t e, std::uint32_t line, std::string_view message) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == 0u && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == e && b.tree.statements[b.r.run.stmt].line == line && m::build_message(b.tree, b.r) == message;
}

}  // namespace

CAD_TEST(statements_of_a_sketch) {
  for (const char* k : {"parallel", "perpendicular", "equal", "angle", "point", "line", "fix", "distance", "was"})
    CAD_CHECK(m::op_takes(m::OpKind::sketch, k));
  for (const char* k : {"tangent", "arc", "radius", "Parallel", "angles", "equals", "symmetric", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::sketch, k));
  // The words are a sketch's own: an op with a list of its own does not take them.
  for (const m::OpKind o : {m::OpKind::pocket, m::OpKind::hole, m::OpKind::fillet, m::OpKind::slot})
    for (const char* k : {"parallel", "perpendicular", "equal", "angle"}) CAD_CHECK(!m::op_takes(o, k));
}

CAD_TEST(the_numbers_and_names) {
  CAD_CHECK(static_cast<int>(SE::same_line) == 19 && static_cast<int>(SE::not_angle) == 22 &&
            static_cast<int>(SE::bad_angle) == 23 && static_cast<int>(SE::zero_lines) == 24);
  CAD_CHECK(static_cast<int>(SE::not_positive) == 18 && static_cast<int>(SE::bad_tolerance) == 20 &&
            static_cast<int>(SE::not_converged) == 21);
  m::SolvedSketch s;
  s.error = m::SolvedSketchError::constraints;
  for (std::uint8_t k = 1; k <= 9; ++k) {
    s.constraints_error = static_cast<CE>(k);
    CAD_CHECK(m::sketch_error_value(s) == 10u + k);
  }
  s.constraints_error = CE::not_angle;
  CAD_CHECK(m::sketch_error_value(s) == 22u);
  s.constraints_error = CE::bad_angle;
  CAD_CHECK(m::sketch_error_value(s) == 23u);
  s.constraints_error = CE::zero_lines;
  CAD_CHECK(m::sketch_error_value(s) == 24u);
  s.error = m::SolvedSketchError::bad_input;
  CAD_CHECK(m::sketch_error_value(s) == 20u);
  s.error = m::SolvedSketchError::not_converged;
  CAD_CHECK(m::sketch_error_value(s) == 21u);

  CAD_CHECK(m::detail::sketch_error_name(19) == "same_line" && m::detail::sketch_error_name(22) == "not_angle" &&
            m::detail::sketch_error_name(23) == "bad_angle" && m::detail::sketch_error_name(24) == "zero_lines");
  CAD_CHECK(m::detail::sketch_error_name(18) == "not_positive" && m::detail::sketch_error_name(20) == "bad_tolerance" &&
            m::detail::sketch_error_name(21) == "not_converged" && m::detail::sketch_error_name(16) == "length_eval");
  for (const int gap : {8, 9, 10, 25, 26, 100, 255})
    CAD_CHECK(m::detail::sketch_error_name(static_cast<std::uint8_t>(gap)) == "unknown");
}

CAD_TEST(profiles_from_the_new_constraints) {
  {
    const Built poly = build(block(pocket(kRhombusPolygon)));
    CAD_REQUIRE(ok(poly));
    CAD_CHECK(std::fabs(volume(poly) - (120000.0 - 1600.0 * std::sqrt(3.0) / 2.0 * 5.0)) < 1e-4);
    const Built sk = build(block(quad(kRhombus) + pocket("sketch(s)")));
    CAD_REQUIRE(ok(sk));
    CAD_CHECK(same_part(sk, poly));
  }
  {
    const Built poly = build(block(pocket(kRectPolygon)));
    const Built sk = build(block(quad(kRect) + pocket("sketch(s)")));
    CAD_REQUIRE(ok(poly) && ok(sk));
    CAD_CHECK(same_part(sk, poly) && std::fabs(volume(sk) - (120000.0 - 6000.0)) < 1e-4);
  }
  {  // A square by `equal` in place of the second distance and `angle 90deg` for the first right angle.
    const Built poly = build(block(pocket("polygon((10, 10), (50, 10), (50, 50), (10, 50))")));
    const Built sk = build(block(
        "  op sketch \"s\" {\n    point a(10, 10)\n    point b(52, 11)\n    point c(48, 52)\n    point d(9, 49)\n"
        "    line a b\n    line b c\n    line c d\n    line d a\n"
        "    fix a\n    horizontal e1\n    angle e1 e2 90deg\n    perpendicular e2 e3\n    parallel e4 e2\n"
        "    distance e1 40\n    equal e2 e1\n  }\n" + pocket("sketch(s)")));
    CAD_REQUIRE(ok(poly) && ok(sk));
    CAD_CHECK(same_part(sk, poly));
  }
}

CAD_TEST(refused_by_name) {
  CAD_CHECK(refused(build(block(quad("    parallel e1 e1\n"))), static_cast<std::uint8_t>(SE::same_line), 14,
                    "op \"s\": op: same_line"));
  CAD_CHECK(refused(build(block(quad("    angle e1 e2 30\n"))), static_cast<std::uint8_t>(SE::not_angle), 14,
                    "op \"s\": op: not_angle"));
  CAD_CHECK(refused(build(block(quad("    fix a\n    angle e1 e2 200deg\n"))), static_cast<std::uint8_t>(SE::bad_angle), 15,
                    "op \"s\": op: bad_angle"));
  CAD_CHECK(refused(build(block("  op sketch \"s\" {\n    point a(1, 1)\n    point b(1, 1)\n    point c(5, 5)\n    point d(5, 5)\n"
                                "    line a b\n    line c d\n    equal e1 e2\n  }\n")),
                    static_cast<std::uint8_t>(SE::zero_lines), 12, "op \"s\": op: zero_lines"));
  CAD_CHECK(refused(build(block(quad("    parallel a b\n"))), static_cast<std::uint8_t>(SE::constraint_form), 14,
                    "op \"s\": op: constraint_form"));
  // A horizontal line parallel to a vertical one, both of some length: the solve cannot meet all of it.
  const Built c = build(block(quad("    fix a\n    horizontal e1\n    vertical e2\n    parallel e1 e2\n    distance e1 40\n    distance e2 30\n")));
  CAD_CHECK(c.parsed && c.r.error == m::BuildError::op && c.r.run.op_error == static_cast<std::uint8_t>(SE::not_converged) &&
            m::build_message(c.tree, c.r) == "op \"s\": op: not_converged");
}
