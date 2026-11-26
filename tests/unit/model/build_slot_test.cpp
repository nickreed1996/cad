// build_slot_test.cpp — acceptance tests for T-317: `op slot` in the build (cad/model/build.hpp,
// cad/model/op_statements.hpp, cad/model/build_report.hpp; D-028).
//
// - has_runner and op_takes: slot has a runner and takes setup, start, end, width, depth and was;
// - a part with a slot builds through build_part, with the pocket's face names;
// - a statement the op does not take stops the build before any op runs;
// - the runner's failures come through and print by name: no_length, skew, a recess word, an
//   argument;
// - slot_error_name: every value by its spelling.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_slot.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;
using E = m::SlotError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

// A block 100 x 60 x 20 with setup top; `ops` starts at line 5.
Built build(const std::string& ops) {
  Built b;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                          "  setup top { access +Z }\n" + ops + "}\n";
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

std::string slot(std::string_view start, std::string_view end, std::string_view depth = "8", std::string_view more = "") {
  return "  op slot \"cable\" {\n    setup top\n    start " + std::string(start) + "\n    end " + std::string(end) +
         "\n    width 6\n    depth " + std::string(depth) + "\n" + std::string(more) + "  }\n";
}

std::size_t count(const Names& names, std::string_view name) {
  return static_cast<std::size_t>(std::count(names.begin(), names.end(), name));
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::slot));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude) && m::has_runner(m::OpKind::contour) && m::has_runner(m::OpKind::revolve) &&
            m::has_runner(m::OpKind::edge_break));
  for (const m::OpKind k : {m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell, m::OpKind::fillet, m::OpKind::chamfer,
                            m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"setup", "start", "end", "width", "depth", "was"}) CAD_CHECK(m::op_takes(m::OpKind::slot, k));
  for (const char* k : {"profile", "corner_radius", "length", "size", "edge", "pattern", "skip", "Start", "ends", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::slot, k));
  // The other kinds' lists are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::pocket, "profile") && !m::op_takes(m::OpKind::pocket, "start"));
  CAD_CHECK(m::op_takes(m::OpKind::edge_break, "edge") && !m::op_takes(m::OpKind::edge_break, "width"));
  CAD_CHECK(m::op_takes(m::OpKind::sweep, "anything"));
}

CAD_TEST(a_part_with_a_slot) {
  {
    const Built b = build(slot("(30, 30)", "(70, 30)"));
    CAD_REQUIRE(ok(b));
    const Names& n = b.r.state.names;
    CAD_CHECK(n.size() == 11u && n[0] == "stock.top" && n[5] == "stock.side[-X]");
    CAD_CHECK(count(n, "cable.floor") == 1u && count(n, "cable.wall[+Y]") == 1u && count(n, "cable.wall[-Y]") == 1u &&
              count(n, "cable.end[+X]") == 1u && count(n, "cable.end[-X]") == 1u);
  }
  {  // `was` is taken; a slot after a face mill, with a hole beside it
    const Built b = build("  op face_mill \"f\" { setup top; depth 1 }\n" + slot("(20, 10)", "(20, 45)", "5", "    was \"groove\"\n") +
                          "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 6\n"
                          "    pattern grid(origin: (60, 30), pitch: (1, 1), count: (1, 1))\n  }\n");
    CAD_REQUIRE(ok(b));
    const Names& n = b.r.state.names;
    CAD_CHECK(count(n, "cable.end[+Y]") == 1u && count(n, "cable.end[-Y]") == 1u && count(n, "cable.wall[+X]") == 1u &&
              count(n, "m.bore") == 1u);
  }
}

CAD_TEST(what_stops_the_build) {
  {  // a statement the op does not take, at that statement (line 11), before any op runs
    const Built b = build(slot("(30, 30)", "(70, 30)", "8", "    corner_radius 1\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.r.op == 0u && b.tree.statements[b.r.stmt].keyword == "corner_radius" &&
              b.tree.statements[b.r.stmt].line == 11u && b.r.state.body.faces.empty());
  }
  {  // the same point twice
    const Built b = build(slot("(30, 30)", "(30, 30)"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::op &&
              b.r.run.op_error == static_cast<std::uint8_t>(E::no_length) && b.tree.statements[b.r.run.stmt].keyword == "end");
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"cable\": op: no_length");
  }
  {  // at an angle
    const Built b = build(slot("(30, 20)", "(70, 40)"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.op_error == static_cast<std::uint8_t>(E::skew));
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"cable\": op: skew");
  }
  {  // what the cut refuses prints as for a pocket; an argument as for every op
    const Built b = build(slot("(30, 30)", "(70, 30)", "20"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::recess);
    CAD_CHECK(m::build_message(b.tree, b.r).rfind("op \"cable\": recess: ", 0) == 0);
    const Built c = build("  op slot \"cable\" {\n    setup top\n    start (1, 2)\n    width 6\n    depth 2\n  }\n");
    CAD_REQUIRE(c.parsed);
    CAD_CHECK(c.r.error == m::BuildError::op && m::build_message(c.tree, c.r) == "op \"cable\": argument: missing");
  }
}

CAD_TEST(the_names_of_the_errors) {
  CAD_CHECK(m::detail::slot_error_name(0) == "none" && m::detail::slot_error_name(1) == "no_length" &&
            m::detail::slot_error_name(2) == "skew");
  CAD_CHECK(m::detail::slot_error_name(3) == "unknown" && m::detail::slot_error_name(255) == "unknown");
  CAD_CHECK(m::detail::slot_error_name(static_cast<std::uint8_t>(E::skew)) == "skew");
  // The other kinds' names are as they were.
  CAD_CHECK(m::detail::edge_break_error_name(13) == "blocked" && m::detail::revolve_error_name(1) == "onto_body");
}
