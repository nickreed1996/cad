// build_contour_test.cpp — acceptance tests for T-276: `op contour` in the build (cad/model/build.hpp,
// cad/model/op_statements.hpp; D-019).
//
// - has_runner and op_takes: contour has a runner and takes setup, profile, corner_radius and was —
//   not depth, plane, height or anything else;
// - build_part runs it: the bracket's stock contoured to a rounded outline, then a pocket and holes
//   cut into the result; with a face mill before it;
// - a statement the op does not take stops the build before the op runs; the runner's own failures
//   come through as op errors with their ContourError;
// - a contour after a pocket is refused (not_block), and an extrude part can be contoured too.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/run_contour.hpp"
#include "cad/model/run_ops.hpp"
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

// Line 5 is the first line of `ops`.
Built build(std::string_view ops, bool process = true) {
  Built b;
  const std::string src = std::string("part \"p\" {\n  units mm\n") +
                          (process ? "  process mill_3axis { stock block(100, 60, 20) }\n" : "  param unused = 1\n") +
                          "  setup top { access +Z }\n" + std::string(ops) + "}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

std::size_t count(const Names& names, std::string_view prefix) {
  std::size_t n = 0;
  for (const std::string& s : names) n += s.rfind(prefix, 0) == 0 ? 1u : 0u;
  return n;
}

bool has(const Names& names, std::string_view name) {
  for (const std::string& s : names)
    if (s == name) return true;
  return false;
}

const char* const kContour =
    "  op contour \"outline\" {\n    setup top\n    profile rect(center: (50, 30), size: (90, 50))\n    corner_radius 5\n  }\n";

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::contour));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude));
  for (const m::OpKind k : {m::OpKind::slot, m::OpKind::edge_break, m::OpKind::revolve, m::OpKind::sweep, m::OpKind::loft,
                            m::OpKind::shell, m::OpKind::fillet, m::OpKind::chamfer, m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"setup", "profile", "corner_radius", "was"}) CAD_CHECK(m::op_takes(m::OpKind::contour, k));
  for (const char* k : {"depth", "plane", "offset", "height", "type", "diameter", "pattern", "skip", "Setup", "profiles",
                        "tool", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::contour, k));
  // The other kinds' lists are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::pocket, "depth") && !m::op_takes(m::OpKind::pocket, "plane"));
  CAD_CHECK(m::op_takes(m::OpKind::extrude, "height") && !m::op_takes(m::OpKind::extrude, "setup"));
  CAD_CHECK(m::op_takes(m::OpKind::revolve, "anything"));
}

CAD_TEST(the_build_runs_it) {
  {
    const Built b = build(kContour);
    CAD_REQUIRE(ok(b));
    const Names& n = b.r.state.names;
    CAD_CHECK(n.size() == 10u && n[0] == "stock.top" && n[1] == "stock.bottom");
    CAD_CHECK(count(n, "outline.wall[") == 4u && count(n, "outline.corner[") == 4u && count(n, "stock.side") == 0u);
  }
  {  // a face mill before, a pocket and holes after: the later ops cut the contoured body
    const Built b = build("  op face_mill \"top_face\" { setup top; depth 1 }\n" + std::string(kContour) +
                          "  op pocket \"slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
                          "    depth 8\n    corner_radius 3\n  }\n"
                          "  op hole \"m[1..2]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                          "    pattern grid(origin: (20, 30), pitch: (60, 1), count: (2, 1))\n  }\n");
    CAD_REQUIRE(ok(b));
    const Names& n = b.r.state.names;
    CAD_CHECK(has(n, "top_face.floor") && has(n, "stock.bottom") && has(n, "slot.floor") && has(n, "m[1].bore") &&
              has(n, "m[2].bore"));
    CAD_CHECK(count(n, "outline.") == 8u && count(n, "stock.side") == 0u);
  }
  {  // a part with no process: an extrude makes the block, a contour trims it
    const Built b = build("  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n"
                          "  op contour \"outline\" {\n    setup top\n    profile circle(center: (50, 30), diameter: 50)\n  }\n",
                          false);
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"outline.wall", "body.start", "body.end"}));
  }
}

CAD_TEST(what_stops_the_build) {
  {  // a statement the op does not take: reported before the op runs, at that statement (line 8)
    const Built b = build("  op contour \"outline\" {\n    setup top\n    profile rect(center: (50, 30), size: (90, 50))\n"
                          "    depth 5\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.tree.statements[b.r.stmt].keyword == "depth" &&
              b.tree.statements[b.r.stmt].line == 8u);
  }
  {  // the runner's own failures: the op's index, the run error and the ContourError
    const Built a = build("  op contour \"outline\" {\n    setup top\n    profile rect(center: (50, 30), size: (100, 50))\n  }\n");
    CAD_REQUIRE(a.parsed);
    CAD_CHECK(a.r.error == m::BuildError::op && a.r.op == 0u && a.r.run.error == m::RunError::op &&
              a.r.run.op_error == static_cast<std::uint8_t>(m::ContourError::outside));
    const Built c = build("  op contour \"outline\" {\n    profile rect(center: (50, 30), size: (90, 50))\n  }\n");
    CAD_REQUIRE(c.parsed);
    CAD_CHECK(c.r.error == m::BuildError::op && c.r.run.error == m::RunError::setup);
  }
  {  // after a pocket the body is no block: the contour (op 1) is refused and names the op
    const Built b = build("  op pocket \"slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
                          "    depth 8\n    corner_radius 3\n  }\n" + std::string(kContour));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::op &&
              b.r.run.op_error == static_cast<std::uint8_t>(m::ContourError::not_block));
    CAD_CHECK(b.tree.statements[b.r.stmt].keyword == "op" && b.tree.statements[b.r.stmt].line == 11u);
  }
}
