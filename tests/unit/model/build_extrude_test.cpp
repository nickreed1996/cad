// build_extrude_test.cpp — acceptance tests for T-244: build_part builds a part with no `process`
// whose first op is `extrude` (D-015), and an extrude op block is limited to its own statements.
//
// - a part with no process and a first op extrude builds: the body is the extrusion and the names are
//   the extrude op's; later ops cut it like any other body;
// - a part with no process whose first op is not an extrude (or that has no op) is still no_process,
//   but only after the setups and ops have been read, so their errors come first;
// - a part with a process and an extrude op: the runner refuses (onto_body) and the stock is kept;
// - has_runner and run_op know extrude; op_takes gives extrude plane, offset, profile, height,
//   corner_radius and was, and the build refuses any other statement in it.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/box3.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

// `part "p" {` is line 1, `units mm` line 2, and `rest` starts on line 3.
Built build(std::string_view rest) {
  Built b;
  const std::string src = "part \"p\" {\n  units mm\n" + std::string(rest) + "}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

// A plate 100 x 60 x 20 extruded up from the XY plane: 4 lines.
const char* const kPlate = "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n";
const char* const kTop = "  setup top { access +Z }\n";
const char* const kPocket =
    "  op pocket \"slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n"
    "    corner_radius 3\n  }\n";

std::uint32_t line(const Built& b, l::StmtId s) { return s < b.tree.statements.size() ? b.tree.statements[s].line : 0u; }
std::string_view keyword(const Built& b, l::StmtId s) {
  return s < b.tree.statements.size() ? std::string_view(b.tree.statements[s].keyword) : std::string_view();
}

// The corners of the body's bounding box are (x0, y0, z0) and (x1, y1, z1).
bool spans(const cad::topo::Body& body, double x0, double y0, double z0, double x1, double y1, double z1) {
  if (body.vertices.empty()) return false;
  double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
  for (const cad::topo::Vertex& v : body.vertices) {
    const double p[3] = {v.point.x, v.point.y, v.point.z};
    for (int k = 0; k < 3; ++k) {
      if (p[k] < lo[k]) lo[k] = p[k];
      if (p[k] > hi[k]) hi[k] = p[k];
    }
  }
  const double want_lo[3] = {x0, y0, z0}, want_hi[3] = {x1, y1, z1};
  for (int k = 0; k < 3; ++k)
    if (std::fabs(lo[k] - want_lo[k]) > 1e-9 || std::fabs(hi[k] - want_hi[k]) > 1e-9) return false;
  return true;
}

}  // namespace

CAD_TEST(a_part_with_no_process) {
  {
    const Built b = build(kPlate);
    CAD_REQUIRE(b.parsed);
    CAD_REQUIRE(b.r.error == m::BuildError::none);
    CAD_CHECK(b.r.state.names ==
              Names({"body.end", "body.start", "body.side[-Y]", "body.side[+X]", "body.side[+Y]", "body.side[-X]"}));
    CAD_CHECK(b.r.state.body.faces.size() == 6u && cad::topo::check_topology(b.r.state.body).empty());
    CAD_CHECK(spans(b.r.state.body, 0.0, 0.0, 0.0, 100.0, 60.0, 20.0));
  }
  {  // a polygon on the YZ plane, moved 5 along X, with a parameter and a setup the op does not use
    const Built b = build(std::string("  param h = 7mm\n") + kTop +
                          "  op extrude \"wedge\" {\n    plane YZ\n    offset 5\n"
                          "    profile polygon((0, 0), (30, 0), (0, 10))\n    height h\n  }\n");
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
    CAD_CHECK(b.r.state.names == Names({"wedge.end", "wedge.start", "wedge.side[1]", "wedge.side[2]", "wedge.side[3]"}));
    CAD_CHECK(spans(b.r.state.body, 5.0, 0.0, 0.0, 12.0, 30.0, 10.0));
    CAD_CHECK(cad::topo::check_topology(b.r.state.body).empty());
  }
}

CAD_TEST(later_ops_cut_the_extrusion) {
  const Built b = build(std::string(kTop) + kPlate + kPocket +
                        "  op hole \"m[1..2]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                        "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 1))\n  }\n");
  CAD_REQUIRE(b.parsed);
  CAD_REQUIRE(b.r.error == m::BuildError::none);
  const Names& n = b.r.state.names;
  // 6 faces of the plate, 9 of the pocket (floor, 4 walls, 4 corners), 2 per hole.
  CAD_REQUIRE(n.size() == 19u);
  CAD_CHECK(n[0] == "body.end" && n[1] == "body.start");
  std::size_t slot = 0, holes = 0, body = 0;
  for (const std::string& s : n) {
    if (s.rfind("slot.", 0) == 0) ++slot;
    if (s.rfind("m[", 0) == 0) ++holes;
    if (s.rfind("body.", 0) == 0) ++body;
    CAD_CHECK(s.rfind("stock.", 0) != 0);
  }
  CAD_CHECK(slot == 9u && holes == 4u && body == 6u);
  CAD_CHECK(cad::topo::check_topology(b.r.state.body).empty());
  CAD_CHECK(spans(b.r.state.body, 0.0, 0.0, 0.0, 100.0, 60.0, 20.0));
}

CAD_TEST(still_no_process) {
  // No op at all; a first op that is not an extrude; an extrude that is not the first op.
  for (const std::string& rest : {std::string(""), std::string(kTop), std::string(kTop) + kPocket,
                                  std::string(kTop) + kPocket + kPlate,
                                  std::string(kTop) + "  op revolve \"r\" {\n  }\n" + kPlate}) {
    const Built b = build(rest);
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::no_process && b.r.stmt == b.tree.root);
    CAD_CHECK(b.r.state.names.empty() && b.r.state.body.faces.empty());
  }
  // The setups and the ops are read first, so their errors come before no_process.
  {
    const Built b = build("  setup Top { access +Z }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::setups && line(b, b.r.stmt) == 3u);
  }
  {
    const Built b = build(std::string(kTop) + kPocket + kPocket);   // the same op name twice
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::ops && line(b, b.r.stmt) == 10u);
  }
  // A process error is still reported first of all.
  {
    const Built b = build("  process mill_3axis { stock block(100, 0, 20) }\n  setup Top { access +Z }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::process && line(b, b.r.stmt) == 3u);
  }
}

CAD_TEST(extrude_on_a_stock_is_refused) {
  const Built b = build(std::string("  process mill_3axis { stock block(100, 60, 20) }\n") + kPlate);
  CAD_REQUIRE(b.parsed);
  CAD_CHECK(b.r.error == m::BuildError::op && b.r.op == 0u && line(b, b.r.stmt) == 4u && keyword(b, b.r.stmt) == "op");
  CAD_CHECK(b.r.run.error == m::RunError::op &&
            b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::onto_body));
  // The stock is kept: the state before the failing op.
  CAD_REQUIRE(b.r.state.names.size() == 6u);
  for (const std::string& s : b.r.state.names) CAD_CHECK(s.rfind("stock.", 0) == 0);
  // A second extrude on a part with no process is refused the same way, the first one kept.
  const Built two = build(std::string(kPlate) + "  op extrude \"boss\" {\n    offset 20\n"
                                                "    profile rect(center: (50, 30), size: (10, 10))\n    height 5\n  }\n");
  CAD_REQUIRE(two.parsed);
  CAD_CHECK(two.r.error == m::BuildError::op && two.r.op == 1u && line(two, two.r.stmt) == 7u);
  CAD_CHECK(two.r.run.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::onto_body));
  CAD_CHECK(two.r.state.names.size() == 6u && two.r.state.names[0] == "body.end");
}

CAD_TEST(a_failing_extrude_leaves_nothing) {
  {  // no height
    const Built b = build("  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.op == 0u && line(b, b.r.stmt) == 3u);
    CAD_CHECK(b.r.run.error == m::RunError::argument && b.r.run.arg == m::ArgError::missing);
    CAD_CHECK(b.r.state.names.empty() && b.r.state.body.faces.empty());
  }
  {  // the extrude fails, so the pocket after it is never run
    const Built b = build(std::string(kTop) +
                          "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 0\n  }\n" +
                          kPocket);
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.op == 0u && b.r.run.error == m::RunError::argument);
    CAD_CHECK(b.r.run.arg == m::ArgError::not_positive && keyword(b, b.r.run.stmt) == "height");
    CAD_CHECK(b.r.state.names.empty());
  }
}

CAD_TEST(the_statements_of_an_extrude) {
  CAD_CHECK(m::has_runner(m::OpKind::extrude));
  for (const m::OpKind k : {m::OpKind::contour, m::OpKind::slot, m::OpKind::edge_break, m::OpKind::revolve,
                            m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell, m::OpKind::fillet,
                            m::OpKind::chamfer, m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"plane", "offset", "profile", "height", "corner_radius", "was"})
    CAD_CHECK(m::op_takes(m::OpKind::extrude, k));
  for (const char* k : {"setup", "depth", "distance", "sketch", "type", "diameter", "pattern", "skip", "Plane",
                        "heights", "", "extrude"})
    CAD_CHECK(!m::op_takes(m::OpKind::extrude, k));
  // The other kinds are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::revolve, "anything") && m::op_takes(m::OpKind::pocket, "corner_radius"));
  CAD_CHECK(!m::op_takes(m::OpKind::pocket, "plane") && !m::op_takes(m::OpKind::hole, "height"));
  CAD_CHECK(!m::op_takes(m::OpKind::face_mill, "offset"));

  {  // a statement the extrude does not take: refused before any op runs
    const Built b = build("  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n"
                          "    height 20\n    depth 5\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.r.op == 0u && line(b, b.r.stmt) == 6u);
    CAD_CHECK(keyword(b, b.r.stmt) == "depth" && b.r.state.names.empty());
  }
  {  // ... also in a part with a process, where it is reported before the runner's refusal
    const Built b = build(std::string("  process mill_3axis { stock block(100, 60, 20) }\n") +
                          "  op extrude \"body\" {\n    setup top\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && line(b, b.r.stmt) == 5u && b.r.state.names.empty());
  }
  {  // `was` is taken and changes nothing
    const Built b = build("  op extrude \"body\" {\n    was \"blank\"\n    profile rect(center: (50, 30), size: (100, 60))\n"
                          "    height 20\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::none && b.r.state.names.size() == 6u && b.r.state.names[0] == "body.end");
  }
  {  // a kind with no runner is still refused first, whatever the part starts from
    const Built b = build(std::string(kPlate) + "  op revolve \"r\" {\n    whatever 1\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::unsupported && b.r.op == 1u && line(b, b.r.stmt) == 7u);
  }
}
