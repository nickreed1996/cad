// run_fillet_test.cpp — acceptance tests for T-365: the runner of `op fillet`
// (cad/model/run_fillet.hpp: run_fillet, FilletError; SPEC §4.1, D-048).
//
// - a fillet on a block's edges, upright and lying, with no setup: one more face named
//   `<op>.fillet`, on a cylinder of the radius; a later op can name it; a param for the radius;
// - what is read and refused: a patterned name, the `edge` and `radius` statements, the edge
//   reference, the cut's refusals at the statement to blame, a neighbour in the way — the part
//   unchanged each time;
// - the error values are fixed.
#include "cad/model/run_fillet.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/process.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::FilletError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::PartState state;     // after the last op that ran
  m::PartState before;    // before the op that failed (or the last op)
  m::RunResult run;       // of the op that failed; none when every op ran
  std::size_t op = 0;     // the index of the op that failed
  bool parsed = false;
};

// What build_part does, with run_fillet for a fillet.
Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d) || b.tree.statements.empty()) return b;
  const m::FileUnits u = m::file_units(b.tree, b.tree.root);
  const m::ParamsResult p = m::collect_params(b.tree, b.tree.root);
  const m::ProcessResult pr = m::read_process(b.tree, b.tree.root, p.params, u.factor);
  const m::SetupsResult su = m::collect_setups(b.tree, b.tree.root);
  const m::OpsResult os = m::collect_ops(b.tree, b.tree.root);
  if (u.error != m::UnitsError::none || p.error != m::ParamError::none || pr.error != m::ProcessError::none ||
      su.error != m::SetupsError::none || os.error != m::OpsError::none)
    return b;
  if (pr.present) b.state = m::stock_state(std::move(cad::ops::make_stock(pr.size, 1e-6).body));
  const m::OpContext ctx{&b.tree, p.params, u.factor, su.setups, 1e-6};
  b.parsed = true;
  for (std::size_t i = 0; i < os.ops.size(); ++i) {
    b.before = b.state;
    b.run = os.ops[i].kind == m::OpKind::fillet ? m::run_fillet(b.state, ctx, os.ops[i])
                                                : m::run_op(b.state, ctx, os.ops[i]);
    if (b.run.error != m::RunError::none) {
      b.op = i;
      return b;
    }
  }
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.run.error == m::RunError::none && b.state.names.size() == b.state.body.faces.size() &&
         cad::topo::check_topology(b.state.body).empty() && cad::topo::check_geometry(b.state.body).empty();
}

// The op failed with RunError::op and this word, and the part is as it was before the op.
bool refused(const Built& b, E e) {
  return b.parsed && b.run.error == m::RunError::op && b.run.op_error == static_cast<std::uint8_t>(e) &&
         b.state.names == b.before.names && b.state.body.faces.size() == b.before.body.faces.size() &&
         b.state.body.edges.size() == b.before.body.edges.size() &&
         b.state.body.vertices.size() == b.before.body.vertices.size() &&
         b.state.body.cylinders.size() == b.before.body.cylinders.size() &&
         cad::topo::check_topology(b.state.body).empty();
}

std::string_view keyword(const Built& b) { return b.tree.statements[b.run.stmt].keyword; }

// The mesh volume is within `slack` under `want` (arcs are chords in a mesh).
bool vol(const Built& b, double want, double slack) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b.state.body);
  if (!pm.ok) return false;
  const double v = cad::mesh::mesh_volume(pm.mesh);
  return v > want - slack && v < want + 1e-6;
}

double corner(double r, double length) { return (r * r - std::numbers::pi * r * r / 4.0) * length; }

// A block 100 x 60 x 20 with NO setup; `rest` is its params and ops.
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n" + std::string(rest) + "}\n";
}

std::string op(std::string_view kind, std::string_view name, std::string_view body) {
  return "  op " + std::string(kind) + " \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

std::string fi(std::string_view name, std::string_view edge, std::string_view radius) {
  return op("fillet", name, "    edge " + std::string(edge) + "\n    radius " + std::string(radius) + "\n");
}

}  // namespace

CAD_TEST(fillets_on_a_block) {
  {  // a lying edge: top and front
    const Built b = build(block(fi("soft", "stock.top & stock.side[-Y]", "5")));
    CAD_REQUIRE(ok(b));
    CAD_REQUIRE(b.state.body.faces.size() == 7u);
    CAD_CHECK(b.state.names.back() == "soft.fillet");
    const cad::topo::Face& f = b.state.body.faces.back();
    CAD_REQUIRE(f.alive && f.surface.kind == cad::topo::SurfaceKind::cylinder);
    const cad::geom::Cylinder& cyl = b.state.body.cylinders[f.surface.index];
    CAD_CHECK(std::fabs(cyl.radius - 5.0) < 1e-12 && std::fabs(cyl.frame.origin.y - 5.0) < 1e-9 &&
              std::fabs(cyl.frame.origin.z - 15.0) < 1e-9);
    CAD_CHECK(vol(b, 120000.0 - corner(5.0, 100.0), 10.0));
    // The other names are untouched and in place.
    CAD_CHECK(b.state.names[0] == b.before.names[0] && b.state.names.size() == b.before.names.size() + 1);
  }
  {  // the sides in the other order name the same edge; an upright edge needs no setup either
    const Built b = build(block(fi("a", "stock.side[-Y] & stock.top", "5") + fi("b", "stock.side[+X] & stock.side[+Y]", "3")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.body.faces.size() == 8u && b.state.names[6] == "a.fillet" && b.state.names[7] == "b.fillet");
    CAD_CHECK(vol(b, 120000.0 - corner(5.0, 100.0) - corner(3.0, 20.0), 12.0));
  }
  {  // the radius from a param, in the file's unit
    const Built b = build("part \"p\" {\n  units cm\n  param r = 0.5\n  process mill_3axis { stock block(10, 6, 2) }\n" +
                          fi("soft", "stock.bottom & stock.side[+Y]", "r") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(std::fabs(b.state.body.cylinders[b.state.body.faces.back().surface.index].radius - 5.0) < 1e-9);
  }
  {  // a later op names the fillet's face: it is a face like any other
    const Built b = build(block(fi("soft", "stock.top & stock.side[-Y]", "5") + fi("again", "soft.fillet & stock.top", "1")));
    // The edge between the fillet and the top is straight, but one of its faces is not a plane.
    CAD_CHECK(refused(b, E::not_planes) && b.op == 1u && keyword(b) == "edge");
  }
}

CAD_TEST(what_is_read_and_refused) {
  {  // a patterned name
    const Built b = build(block(op("fillet", "f[1..2]", "    edge stock.top & stock.side[-Y]\n    radius 1\n")));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::count);
  }
  {  // no edge statement; the edge statement's form; no radius; a radius that is not positive
    const Built b = build(block(op("fillet", "f", "    radius 1\n")));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::argument && b.run.arg == m::ArgError::missing);
    const Built f = build(block(op("fillet", "f", "    edge stock.top stock.bottom\n    radius 1\n")));
    CAD_CHECK(f.parsed && f.run.error == m::RunError::argument && f.run.arg == m::ArgError::bad_form && keyword(f) == "edge");
    const Built s = build(block(op("fillet", "f", "    edge stock.top & stock.side[-Y]\n")));
    CAD_CHECK(s.parsed && s.run.error == m::RunError::argument && s.run.arg == m::ArgError::missing);
    const Built z = build(block(fi("f", "stock.top & stock.side[-Y]", "0")));
    CAD_CHECK(z.parsed && z.run.error == m::RunError::argument && z.run.arg == m::ArgError::not_positive && keyword(z) == "radius");
    // `size` is the chamfer's word, not the fillet's.
    const Built w = build(block(op("fillet", "f", "    edge stock.top & stock.side[-Y]\n    size 1\n")));
    CAD_CHECK(w.parsed && w.run.error == m::RunError::argument && w.run.arg == m::ArgError::missing);
    // The edge statement is judged before the radius, the radius before the reference.
    const Built o = build(block(op("fillet", "f", "    edge stock.top stock.bottom\n")));
    CAD_CHECK(o.run.error == m::RunError::argument && o.run.arg == m::ArgError::bad_form);
    const Built q = build(block(fi("f", "stock.top", "0")));
    CAD_CHECK(q.run.error == m::RunError::argument && q.run.arg == m::ArgError::not_positive);
  }
  {  // the reference
    const Built b = build(block(fi("f", "stock.top", "1")));
    CAD_CHECK(refused(b, E::not_edge) && keyword(b) == "edge");
    const Built u = build(block(fi("f", "stock.top & stock.lid", "1")));
    CAD_CHECK(refused(u, E::unknown_face) && keyword(u) == "edge");
    const Built s = build(block(fi("f", "stock.top & stock.top", "1")));
    CAD_CHECK(refused(s, E::same_face) && keyword(s) == "edge");
    const Built n = build(block(fi("f", "stock.top & stock.bottom", "1")));
    CAD_CHECK(refused(n, E::no_edge) && keyword(n) == "edge");
  }
  {  // the cut: too big is the radius's fault; the edge's kind is the edge's
    const Built b = build(block(fi("f", "stock.top & stock.side[-Y]", "20")));
    CAD_CHECK(refused(b, E::too_big) && keyword(b) == "radius");
    CAD_CHECK(b.run.expr != 0);
    // A round rim is not a straight edge: the fillet does not take it yet.
    const std::string hole = "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
                             "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
    const Built r = build(block(hole + fi("f", "m.bore & stock.top", "1")));
    CAD_CHECK(refused(r, E::bad_edge) && keyword(r) == "edge" && r.op == 1u);
  }
  {  // a neighbour in the way: a hole of radius 3 whose rim is 3 from the edge
    const std::string hole = "  setup top { access +Z }\n  op hole \"h\" {\n    setup top\n    type drilled\n    diameter 6\n    depth 5\n"
                             "    pattern grid(origin: (30, 6), pitch: (1, 1), count: (1, 1))\n  }\n";
    const Built b = build(block(hole + fi("f", "stock.top & stock.side[-Y]", "3")));
    CAD_CHECK(refused(b, E::blocked) && keyword(b) == "edge" && b.op == 1u);
    const Built c = build(block(hole + fi("f", "stock.top & stock.side[-Y]", "2.9")));
    CAD_CHECK(ok(c) && c.state.names.back() == "f.fillet");
  }
}

CAD_TEST(the_error_values) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::not_edge) == 1 && static_cast<int>(E::unknown_face) == 2 &&
            static_cast<int>(E::same_face) == 3 && static_cast<int>(E::no_edge) == 4 && static_cast<int>(E::many_edges) == 5 &&
            static_cast<int>(E::bad_edge) == 6 && static_cast<int>(E::bad_radius) == 7 && static_cast<int>(E::not_planes) == 8 &&
            static_cast<int>(E::not_square) == 9 && static_cast<int>(E::concave) == 10 && static_cast<int>(E::bad_corner) == 11 &&
            static_cast<int>(E::too_big) == 12 && static_cast<int>(E::blocked) == 13);
}
