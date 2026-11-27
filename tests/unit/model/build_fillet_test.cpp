// build_fillet_test.cpp — acceptance tests for T-366: `op fillet` in the build
// (cad/model/build.hpp, op_statements.hpp, build_report.hpp; SPEC §4.1, D-048).
//
// - the op has a runner and a statement list: `edge`, `radius`, `was` — no `setup`, no `size`;
// - parts with fillets build: on a block with and without setups, beside other ops, on a part with
//   no process;
// - what stops the build: a statement the op does not take (before any op runs), and the runner's
//   refusals, printed by name;
// - the names of the fillet's error values.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/run_fillet.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;
using E = m::FilletError;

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

// The mesh volume is within `slack` under `want` (arcs are chords in a mesh).
bool vol(const Built& b, double want, double slack) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b.r.state.body);
  if (!pm.ok) return false;
  const double v = cad::mesh::mesh_volume(pm.mesh);
  return v > want - slack && v < want + 1e-6;
}

double corner(double r, double length) { return (r * r - std::numbers::pi * r * r / 4.0) * length; }

// A block 100 x 60 x 20 with setup top and a hole 10 across, 12 deep at (50, 30).
std::string plate(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n" + std::string(rest) + "}\n";
}

std::string fi(std::string_view name, std::string_view edge, std::string_view radius, std::string_view more = "") {
  return "  op fillet \"" + std::string(name) + "\" {\n    edge " + std::string(edge) + "\n    radius " +
         std::string(radius) + "\n" + std::string(more) + "  }\n";
}

bool refused(const Built& b, E e, std::size_t op) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == static_cast<std::uint8_t>(e);
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::fillet));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude) && m::has_runner(m::OpKind::contour) && m::has_runner(m::OpKind::revolve) &&
            m::has_runner(m::OpKind::edge_break) && m::has_runner(m::OpKind::slot) && m::has_runner(m::OpKind::chamfer));
  for (const m::OpKind k : {m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell, m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"edge", "radius", "was"}) CAD_CHECK(m::op_takes(m::OpKind::fillet, k));
  for (const char* k : {"setup", "size", "depth", "edges", "Radius", "diameter", "pattern", "skip", "profile", "angle",
                        "type", "anything", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::fillet, k));
  // The other kinds' lists are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::chamfer, "size") && !m::op_takes(m::OpKind::chamfer, "radius") &&
            !m::op_takes(m::OpKind::chamfer, "setup"));
  CAD_CHECK(m::op_takes(m::OpKind::edge_break, "setup") && !m::op_takes(m::OpKind::edge_break, "radius"));
  CAD_CHECK(m::op_takes(m::OpKind::sweep, "anything") && m::op_takes(m::OpKind::mirror, "setup"));
}

CAD_TEST(parts_with_fillets) {
  {  // a block with no setup at all; `was` is taken
    const Built b = build(block(fi("soft", "stock.top & stock.side[-Y]", "5", "    was \"round\"\n")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"stock.top", "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                                        "stock.side[-X]", "soft.fillet"}));
    CAD_CHECK(b.r.state.body.faces[6].surface.kind == cad::topo::SurfaceKind::cylinder);
    CAD_CHECK(vol(b, 120000.0 - corner(5.0, 100.0), 10.0));
  }
  {  // beside a hole and a chamfer, on a plate with a setup: the fillet needs none
    const Built b = build(plate(fi("f", "stock.side[+X] & stock.side[+Y]", "4") +
                                "  op chamfer \"c\" {\n    edge m.bore & stock.top\n    size 0.5\n  }\n" +
                                fi("g", "stock.bottom & stock.side[-Y]", "2")));
    CAD_REQUIRE(ok(b));
    std::size_t fillets = 0;
    for (const std::string& n : b.r.state.names) fillets += (n == "f.fillet" || n == "g.fillet") ? 1u : 0u;
    CAD_CHECK(fillets == 2u && b.r.state.names.size() == 11u);
  }
  {  // a part with no process: an extruded plate
    const Built b = build("part \"e\" {\n  units mm\n"
                          "  op extrude \"body\" {\n    plane XY\n    offset 0\n    profile rect(center: (0, 0), size: (40, 30))\n    height 10\n  }\n" +
                          fi("soft", "body.end & body.side[-Y]", "2") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.back() == "soft.fillet" && b.r.state.body.faces.size() == 7u);
  }
}

CAD_TEST(what_stops_the_build) {
  {  // a setup statement: the op does not take one (line 15), and no op has run
    const Built b = build(plate(fi("f", "stock.top & stock.side[-Y]", "2", "    setup top\n")));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.r.op == 1u && b.tree.statements[b.r.stmt].keyword == "setup" &&
              b.tree.statements[b.r.stmt].line == 15u);
    CAD_CHECK(b.r.state.body.faces.empty());
  }
  {  // the chamfer's word
    const Built b = build(block("  op fillet \"f\" {\n    edge stock.top & stock.side[-Y]\n    size 2\n  }\n"));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::statement && b.tree.statements[b.r.stmt].keyword == "size");
  }
  {  // the runner's refusals, by name
    const Built n = build(block(fi("d", "stock.top", "2")));
    CAD_CHECK(refused(n, E::not_edge, 0) && n.tree.statements[n.r.run.stmt].keyword == "edge");
    CAD_CHECK(m::build_message(n.tree, n.r) == "op \"d\": op: not_edge");
    const Built t = build(block(fi("d", "stock.top & stock.side[-Y]", "20")));
    CAD_CHECK(refused(t, E::too_big, 0) && t.tree.statements[t.r.run.stmt].keyword == "radius");
    CAD_CHECK(m::build_message(t.tree, t.r) == "op \"d\": op: too_big");
    const Built r = build(plate(fi("d", "m.bore & stock.top", "1")));
    CAD_CHECK(refused(r, E::bad_edge, 1) && m::build_message(r.tree, r.r) == "op \"d\": op: bad_edge");
    const Built p = build(block(fi("a", "stock.top & stock.side[-Y]", "5") + fi("d", "a.fillet & stock.top", "1")));
    CAD_CHECK(refused(p, E::not_planes, 1) && m::build_message(p.tree, p.r) == "op \"d\": op: not_planes");
    // An argument error is printed as an argument error.
    const Built z = build(block(fi("d", "stock.top & stock.side[-Y]", "0")));
    CAD_CHECK(z.parsed && z.r.error == m::BuildError::op && z.r.run.error == m::RunError::argument);
  }
}

CAD_TEST(the_error_names) {
  const char* names[] = {"none", "not_edge", "unknown_face", "same_face", "no_edge", "many_edges", "bad_edge",
                         "bad_radius", "not_planes", "not_square", "concave", "bad_corner", "too_big", "blocked"};
  for (std::uint8_t i = 0; i < 14; ++i) CAD_CHECK(m::detail::fillet_error_name(i) == names[i]);
  CAD_CHECK(m::detail::fillet_error_name(14) == "unknown" && m::detail::fillet_error_name(255) == "unknown");
  // The chamfer's names are their own: the two lists differ from 7 on.
  CAD_CHECK(m::detail::edge_break_error_name(7) == "bad_size" && m::detail::fillet_error_name(7) == "bad_radius");
}
