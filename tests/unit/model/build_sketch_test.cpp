// build_sketch_test.cpp — acceptance tests for T-376: `op sketch` in the build
// (cad/model/build.hpp, build_report.hpp; D-050, D-052).
//
// - the op has a runner; a part with sketches builds exactly the part it builds without them;
// - a part with no process may write sketches before the extrude that makes its body;
// - what stops the build: a statement a sketch does not take (before any op runs), and the runner's
//   refusals, printed by name, in file order with the other ops;
// - the names of the sketch's error values.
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
#include "cad/model/op_list.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::SketchError;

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

// A block 100 x 60 x 20 with setup top; `rest` are its ops (the first on line 5).
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" +
         std::string(rest) + "}\n";
}

// A sketch op of 8 lines: a rectangle 40 x 30, fully constrained, with `more` before its closing line.
std::string sk(std::string_view name, std::string_view more = "") {
  return "  op sketch \"" + std::string(name) +
         "\" {\n    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n"
         "    line a b\n    line b c\n"
         "    fix a\n    horizontal e1\n    vertical e2\n    distance e1 40\n    distance e2 30\n" +
         std::string(more) + "  }\n";
}

const char* const kPocket =
    "  op pocket \"win\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n  }\n";

const char* const kExtrude =
    "  op extrude \"body\" {\n    plane XY\n    offset 0\n    profile rect(center: (0, 0), size: (40, 30))\n    height 10\n  }\n";

bool refused(const Built& b, E e, std::size_t op, std::uint32_t line) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == static_cast<std::uint8_t>(e) && b.tree.statements[b.r.run.stmt].line == line;
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::sketch));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude) && m::has_runner(m::OpKind::contour) && m::has_runner(m::OpKind::revolve) &&
            m::has_runner(m::OpKind::edge_break) && m::has_runner(m::OpKind::slot) && m::has_runner(m::OpKind::chamfer) &&
            m::has_runner(m::OpKind::fillet));
  for (const m::OpKind k : {m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell, m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
}

CAD_TEST(parts_with_sketches) {
  // The part without sketches, to compare with.
  const Built plain = build(block(kPocket));
  CAD_REQUIRE(ok(plain));
  {  // A sketch before, between and after other ops changes nothing: same faces, same names.
    const Built b = build(block(sk("s1") + kPocket + sk("s2", "    was \"old\"\n")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == plain.r.state.names && b.r.state.body.faces.size() == plain.r.state.body.faces.size());
    CAD_CHECK(b.r.state.body.vertices.size() == plain.r.state.body.vertices.size());
  }
  {  // Only a sketch: the stock, untouched.
    const Built b = build(block(sk("only")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.body.faces.size() == 6u);
  }
  {  // An under-constrained and an empty sketch build.
    CAD_CHECK(ok(build(block("  op sketch \"loose\" {\n    point a(0, 0)\n    point b(5, 5)\n    line a b\n  }\n"))));
    CAD_CHECK(ok(build(block("  op sketch \"nothing\" {\n  }\n"))));
  }
}

CAD_TEST(no_process) {
  // With no process the body comes from the first SHAPE op, which must be an extrude or a revolve;
  // sketches written before it do not count.
  const Built plain = build(std::string("part \"e\" {\n  units mm\n") + kExtrude + "}\n");
  CAD_REQUIRE(ok(plain));
  {
    const Built b = build("part \"e\" {\n  units mm\n" + sk("s1") + sk("s2") + kExtrude + sk("s3") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == plain.r.state.names);
  }
  {  // Only sketches: there is no body to build.
    const Built b = build("part \"e\" {\n  units mm\n" + sk("s1") + "}\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::no_process && b.r.stmt == b.tree.root);
  }
  {  // A sketch, then an op that is not an extrude or a revolve: as before.
    const Built b = build("part \"e\" {\n  units mm\n  setup top { access +Z }\n" + sk("s1") + kPocket + kExtrude + "}\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::no_process);
    const Built c = build(std::string("part \"e\" {\n  units mm\n  setup top { access +Z }\n") + kPocket + "}\n");
    CAD_CHECK(c.parsed && c.r.error == m::BuildError::no_process);
    const Built none = build("part \"e\" {\n  units mm\n}\n");
    CAD_CHECK(none.parsed && none.r.error == m::BuildError::no_process);
  }
  {  // The sketch before the extrude is still run: its error is reported, at the sketch (op 0).
    const Built b = build("part \"e\" {\n  units mm\n  op sketch \"s\" {\n    point a(0, 0)\n    fix z\n  }\n" +
                          std::string(kExtrude) + "}\n");
    CAD_CHECK(refused(b, E::unknown_point, 0, 5) && b.r.state.body.faces.empty());
  }
}

CAD_TEST(what_stops_the_build) {
  {  // A statement a sketch does not take (line 16), found before any op runs.
    const Built b = build(block(sk("s", "    setup top\n") + kPocket));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.r.op == 0u && b.tree.statements[b.r.stmt].keyword == "setup" &&
              b.tree.statements[b.r.stmt].line == 16u);
    CAD_CHECK(m::build_message(b.tree, b.r) == "unknown statement in this op: setup");
    CAD_CHECK(b.r.state.body.faces.empty());
  }
  {  // A constraint with no reader yet is such a statement.
    const Built b = build(block(sk("s", "    parallel e1 e2\n")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::statement && b.tree.statements[b.r.stmt].keyword == "parallel");
  }
  {  // The runner's refusals, by name.
    const Built p = build(block("  op sketch \"s\" {\n    point a(0, 0)\n    point a(1, 1)\n  }\n"));
    CAD_CHECK(refused(p, E::duplicate_point, 0, 7) && m::build_message(p.tree, p.r) == "op \"s\": op: duplicate_point");
    const Built c = build(block(sk("s", "    distance a b 0\n")));
    CAD_CHECK(refused(c, E::not_positive, 0, 16) && m::build_message(c.tree, c.r) == "op \"s\": op: not_positive");
    const Built u = build(block(sk("s", "    horizontal e7\n")));
    CAD_CHECK(refused(u, E::unknown_line, 0, 16) && m::build_message(u.tree, u.r) == "op \"s\": op: unknown_line");
    // Contradictory: e1 is asked to be 40 long (line 14) and 50 long (line 16); the first of the two
    // equally bad statements is named.
    const Built n = build(block(sk("s", "    distance e1 50\n")));
    CAD_CHECK(n.parsed && n.r.error == m::BuildError::op && n.r.run.op_error == static_cast<std::uint8_t>(E::not_converged));
    CAD_CHECK(m::build_message(n.tree, n.r) == "op \"s\": op: not_converged");
  }
  {  // In file order: the pocket before the bad sketch has been cut, the one after it has not.
    const Built b = build(block(std::string(kPocket) + "  op sketch \"s\" {\n    point e1(0, 0)\n  }\n" +
                                "  op pocket \"late\" {\n    setup top\n    profile rect(center: (20, 30), size: (10, 10))\n    depth 2\n    corner_radius 3\n  }\n"));
    CAD_CHECK(refused(b, E::reserved_name, 1, 12));
    bool win = false;
    bool late = false;
    for (const std::string& name : b.r.state.names) {
      win = win || name.rfind("win.", 0) == 0;
      late = late || name.rfind("late.", 0) == 0;
    }
    CAD_CHECK(win && !late);
  }
  {  // A range in a sketch's name.
    const Built b = build(block("  op sketch \"s[1..2]\" {\n  }\n"));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == m::RunError::count);
  }
}

CAD_TEST(the_error_names) {
  struct Row {
    std::uint8_t value;
    const char* name;
  };
  const Row rows[] = {{0, "none"},
                      {1, "point_form"},
                      {2, "reserved_name"},
                      {3, "duplicate_point"},
                      {4, "point_eval"},
                      {5, "point_not_length"},
                      {6, "line_unknown_point"},
                      {7, "line_same_point"},
                      {11, "unknown_statement"},
                      {12, "constraint_form"},
                      {13, "unknown_point"},
                      {14, "unknown_line"},
                      {15, "same_point"},
                      {16, "length_eval"},
                      {17, "not_length"},
                      {18, "not_positive"},
                      {20, "bad_tolerance"},
                      {21, "not_converged"}};
  for (const Row& r : rows) CAD_CHECK(m::detail::sketch_error_name(r.value) == r.name);
  for (const int gap : {8, 9, 10, 19, 22, 23, 100, 255})
    CAD_CHECK(m::detail::sketch_error_name(static_cast<std::uint8_t>(gap)) == "unknown");
  // The other ops' names are their own.
  CAD_CHECK(m::detail::fillet_error_name(2) == "unknown_face" && m::detail::sketch_error_name(2) == "reserved_name");
}
