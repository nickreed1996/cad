// build_revolve_test.cpp — acceptance tests for T-286: `op revolve` in the build (cad/model/build.hpp,
// cad/model/op_statements.hpp, cad/model/build_report.hpp; D-021).
//
// - has_runner and op_takes: revolve has a runner and takes axis, profile and was — nothing else;
// - a part with no process may start with a revolve: the shaft builds, and a hole is drilled into
//   its end; with a process the revolve is refused (onto_body), like an extrude;
// - a revolve that is not the first op of a part with no process is still no_process, and the
//   message names both ways to start a part;
// - a statement the op does not take stops the build before the op runs; the runner's failures
//   come through with their RevolveError and print by name.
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
#include "cad/model/op_statements.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_revolve.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

// Line 3 is the first line of `rest` (line 4 when `process` adds its line).
Built build(std::string_view rest, bool process = false) {
  Built b;
  const std::string src = std::string("part \"p\" {\n  units mm\n") +
                          (process ? "  process mill_3axis { stock block(100, 60, 20) }\n" : "") + std::string(rest) + "}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

const char* const kShaft =
    "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n  }\n";

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::revolve));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude) && m::has_runner(m::OpKind::contour));
  for (const m::OpKind k : {m::OpKind::slot, m::OpKind::edge_break, m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell,
                            m::OpKind::fillet, m::OpKind::chamfer, m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"axis", "profile", "was"}) CAD_CHECK(m::op_takes(m::OpKind::revolve, k));
  for (const char* k : {"setup", "depth", "plane", "offset", "height", "corner_radius", "angle", "Axis", "axes", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::revolve, k));
  // The other kinds' lists are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::extrude, "height") && !m::op_takes(m::OpKind::extrude, "axis"));
  CAD_CHECK(m::op_takes(m::OpKind::contour, "setup") && !m::op_takes(m::OpKind::contour, "axis"));
  CAD_CHECK(m::op_takes(m::OpKind::sweep, "anything"));
}

CAD_TEST(a_part_that_starts_with_a_revolve) {
  {
    const Built b = build(kShaft);
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.shoulder[1]", "shaft.side[2]", "shaft.end"}));
  }
  {  // a hole drilled into the shaft's end, along its axis
    const Built b = build(std::string(kShaft) +
                          "  setup tip { access +Z }\n"
                          "  op hole \"bore\" {\n    setup tip\n    type drilled\n    diameter 5\n    depth 12\n"
                          "    pattern grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))\n  }\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 7u && b.r.state.names[5] == "bore.bore" && b.r.state.names[6] == "bore.floor");
  }
  {  // with a process the part already has its stock: the revolve is refused, like an extrude
    const Built b = build(kShaft, true);
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.op == 0u && b.r.run.error == m::RunError::op &&
              b.r.run.op_error == static_cast<std::uint8_t>(m::RevolveError::onto_body));
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"shaft\": op: onto_body");
  }
}

CAD_TEST(no_process) {
  const std::string msg =
      "no process: the part needs `process mill_3axis { stock block(x, y, z) }`, or an `op extrude` or `op revolve` as its "
      "first op";
  {  // no op at all
    const Built b = build("");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::no_process && b.r.stmt == b.tree.root && m::build_message(b.tree, b.r) == msg);
  }
  {  // a revolve that is not the first op
    const Built b = build("  setup top { access +Z }\n  op face_mill \"f\" { setup top; depth 1 }\n" + std::string(kShaft));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::no_process && m::build_message(b.tree, b.r) == msg);
  }
  {  // an extrude first still works, and a revolve after it is refused by its runner
    const Built b = build("  op extrude \"body\" {\n    profile rect(center: (0, 0), size: (10, 10))\n    height 5\n  }\n" +
                          std::string(kShaft));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.op == 1u &&
              b.r.run.op_error == static_cast<std::uint8_t>(m::RevolveError::onto_body));
  }
}

CAD_TEST(what_stops_the_build) {
  {  // a statement the op does not take, at that statement (line 5), before the op runs
    const Built b = build("  op revolve \"shaft\" {\n    axis Z\n    angle 180deg\n"
                          "    profile polygon((0, 0), (10, 0), (10, 20), (0, 20))\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.tree.statements[b.r.stmt].keyword == "angle" &&
              b.tree.statements[b.r.stmt].line == 5u);
  }
  {  // a profile the op refuses: named, at the profile statement
    const Built b = build("  op revolve \"shaft\" {\n    profile polygon((0, 0), (10, 0), (10, 8), (10, 20), (0, 20))\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.op_error == static_cast<std::uint8_t>(m::RevolveError::no_corner));
    CAD_CHECK(b.tree.statements[b.r.run.stmt].keyword == "profile" && m::build_message(b.tree, b.r) == "op \"shaft\": op: no_corner");
  }
  {  // a bad axis
    const Built b = build("  op revolve \"shaft\" {\n    axis W\n    profile polygon((0, 0), (10, 0), (10, 20), (0, 20))\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::argument &&
              m::build_message(b.tree, b.r) == "op \"shaft\": argument: bad_form");
  }
}
