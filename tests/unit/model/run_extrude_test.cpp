// run_extrude_test.cpp — acceptance tests for T-242: run_extrude in cad/model/run_extrude.hpp, the
// runner of `op extrude` (D-015) on an empty part.
//
// - a rect on the default plane: the box, named body.end, body.start, body.side[-Y] ...;
// - a polygon on each plane with an offset: the solid where D-012 puts it, sides numbered by the
//   file's edges; parameters and units;
// - errors, in order, each with the statement to blame and the state unchanged: a part that already
//   has a body, a patterned name, the plane, the profile, the height, a corner_radius, the solid's.
#include "cad/model/run_extrude.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/box3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

struct Ran {
  l::SyntaxTree tree;
  m::PartState state;
  m::RunResult r;
  bool parsed = false;
};

// `op extrude "<name>" {` is on line 4 and `body` starts on line 5. `start` is the state before.
Ran run(std::string_view body, std::string_view name = "body", std::string_view units = "mm", m::PartState start = {}) {
  Ran x;
  const std::string src = "part \"spacer\" {\n  units " + std::string(units) + "\n  param t = 4mm\n  op extrude \"" +
                          std::string(name) + "\" {\n" + std::string(body) + "  }\n}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), x.tree, d) || x.tree.statements.empty()) return x;
  const m::ParamsResult params = m::collect_params(x.tree, x.tree.root);
  const m::FileUnits u = m::file_units(x.tree, x.tree.root);
  const m::SetupsResult setups = m::collect_setups(x.tree, x.tree.root);
  const m::OpsResult ops = m::collect_ops(x.tree, x.tree.root);
  if (params.error != m::ParamError::none || u.error != m::UnitsError::none || setups.error != m::SetupsError::none ||
      ops.error != m::OpsError::none || ops.ops.size() != 1u)
    return x;
  m::OpContext ctx;
  ctx.tree = &x.tree;
  ctx.params = std::span<const m::Param>(params.params.data(), params.params.size());
  ctx.file_factor = u.factor;
  ctx.setups = std::span<const m::SetupRecord>(setups.setups.data(), setups.setups.size());
  ctx.tol = 1e-6;
  x.state = std::move(start);
  x.parsed = true;
  x.r = m::run_extrude(x.state, ctx, ops.ops[0]);
  return x;
}

bool good(const Ran& x) {
  return x.parsed && x.r.error == m::RunError::none && cad::topo::check_topology(x.state.body).empty() &&
         cad::topo::check_geometry(x.state.body).empty() && x.state.names.size() == x.state.body.faces.size();
}

double volume(const cad::topo::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 64);
  return cm.error == cad::mesh::CurvedMeshError::none ? cad::mesh::mesh_volume(cm.mesh) : -1.0;
}

bool box_is(const cad::topo::Body& b, double x0, double y0, double z0, double x1, double y1, double z1) {
  cad::math::Box3 box{};
  for (const cad::topo::Vertex& v : b.vertices) box = cad::math::expanded(box, v.point);
  const auto near = [](double a, double c) { return std::fabs(a - c) < 1e-9; };
  return near(box.lo.x, x0) && near(box.lo.y, y0) && near(box.lo.z, z0) && near(box.hi.x, x1) && near(box.hi.y, y1) &&
         near(box.hi.z, z1);
}

// Failed with `e` at the statement with `keyword` on `line`, and nothing was built.
bool failed(const Ran& x, m::RunError e, std::string_view keyword, std::uint32_t line) {
  if (!x.parsed || x.r.error != e || x.r.stmt >= x.tree.statements.size()) return false;
  const l::Statement& s = x.tree.statements[x.r.stmt];
  return s.keyword == keyword && s.line == line && x.state.body.faces.empty() && x.state.names.empty();
}

}  // namespace

CAD_TEST(rect_on_the_default_plane) {
  const Ran x = run("    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n");
  CAD_REQUIRE(good(x));
  CAD_CHECK(x.state.names == Names({"body.end", "body.start", "body.side[-Y]", "body.side[+X]", "body.side[+Y]", "body.side[-X]"}));
  CAD_CHECK(box_is(x.state.body, 0.0, 0.0, 0.0, 100.0, 60.0, 20.0));
  CAD_CHECK(std::fabs(volume(x.state.body) - 120000.0) < 1e-6);
  // The op's own name, a parameter as the height, statements in another order.
  const Ran y = run("    height 2 * t\n    plane XY\n    profile rect(center: (0, 0), size: (10, t))\n", "base_plate");
  CAD_REQUIRE(good(y));
  CAD_CHECK(y.state.names[0] == "base_plate.end" && y.state.names[2] == "base_plate.side[-Y]");
  CAD_CHECK(box_is(y.state.body, -5.0, -2.0, 0.0, 5.0, 2.0, 8.0));
  // Inches.
  const Ran z = run("    profile rect(center: (1, 1), size: (2, 2))\n    height 1\n    offset 1\n", "body", "in");
  CAD_REQUIRE(good(z));
  CAD_CHECK(box_is(z.state.body, 0.0, 0.0, 25.4, 50.8, 50.8, 50.8));
}

CAD_TEST(planes_and_polygons) {
  // XZ: (u, v) = (x, z), from y = 5 to y = 12.
  {
    const Ran x = run("    plane XZ\n    offset 5\n    profile rect(center: (50, 10), size: (100, 20))\n    height 7\n");
    CAD_REQUIRE(good(x));
    CAD_CHECK(box_is(x.state.body, 0.0, 5.0, 0.0, 100.0, 12.0, 20.0));
    CAD_CHECK(x.state.names == Names({"body.end", "body.start", "body.side[-X]", "body.side[+Z]", "body.side[+X]", "body.side[-Z]"}));
  }
  // YZ with a negative offset: (u, v) = (y, z), from x = -3 to x = 0.
  {
    const Ran x = run("    plane YZ\n    offset -3\n    profile rect(center: (30, 10), size: (60, 20))\n    height 3\n");
    CAD_REQUIRE(good(x));
    CAD_CHECK(box_is(x.state.body, -3.0, 0.0, 0.0, 0.0, 60.0, 20.0));
    CAD_CHECK(x.state.names[2] == "body.side[-Z]" && x.state.names[3] == "body.side[+Y]");
  }
  // A polygon: the sides are numbered by the file's edges.
  {
    const Ran x = run("    profile polygon((30, 20), (52, 22), (41, 34))\n    height 10\n");
    CAD_REQUIRE(good(x));
    CAD_CHECK(x.state.names == Names({"body.end", "body.start", "body.side[1]", "body.side[2]", "body.side[3]"}));
    CAD_CHECK(std::fabs(volume(x.state.body) - 1430.0) < 1e-6);
  }
  {
    // Listed clockwise, and on XZ: the faces come in another order, each still named by its edge.
    const Ran x = run("    profile polygon((30, 20), (41, 34), (52, 22))\n    height 10\n");
    CAD_REQUIRE(good(x));
    CAD_CHECK(x.state.names == Names({"body.end", "body.start", "body.side[3]", "body.side[2]", "body.side[1]"}));
    const Ran y = run("    plane XZ\n    profile polygon((30, 20), (52, 22), (41, 34))\n    height 10\n");
    CAD_REQUIRE(good(y));
    CAD_CHECK(y.state.names == Names({"body.end", "body.start", "body.side[3]", "body.side[2]", "body.side[1]"}));
    CAD_CHECK(box_is(y.state.body, 30.0, 0.0, 20.0, 52.0, 10.0, 34.0));
  }
  // A rectangle written as a polygon is a polygon: numbered sides.
  {
    const Ran x = run("    profile polygon((0, 0), (10, 0), (10, 5), (0, 5))\n    height 1\n");
    CAD_REQUIRE(good(x));
    CAD_CHECK(x.state.names[2] == "body.side[1]" && x.state.names[5] == "body.side[4]");
  }
}

CAD_TEST(errors) {
  using R = m::RunError;
  using A = m::ArgError;
  // The part already has a body: refused before anything is read, the state left alone.
  {
    m::PartState stock = m::stock_state(cad::ops::make_stock({100.0, 60.0, 20.0}, 1e-6).body);
    const Ran x = run("    plane ZX\n", "body", "mm", stock);
    CAD_REQUIRE(x.parsed);
    CAD_CHECK(x.r.error == R::op && x.r.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::onto_body));
    CAD_CHECK(x.tree.statements[x.r.stmt].keyword == "op" && x.state.names.size() == 6u && x.state.body.faces.size() == 6u);
  }
  // A patterned name.
  CAD_CHECK(failed(run("    plane ZX\n", "body[1..2]"), R::count, "op", 4));
  // The plane and the offset (read_plane's errors), before the profile.
  {
    const Ran x = run("    plane ZX\n    profile ellipse(1, 2)\n");
    CAD_CHECK(failed(x, R::argument, "plane", 5) && x.r.arg == A::bad_form && x.r.expr != 0u);
    const Ran y = run("    offset 30deg\n    profile ellipse(1, 2)\n");
    CAD_CHECK(failed(y, R::argument, "offset", 5) && y.r.arg == A::not_length);
  }
  // The profile, before the height: missing, a rect's own error, a polygon's, a shape with no reader.
  {
    const Ran x = run("    height 0\n");
    CAD_CHECK(x.parsed && x.r.error == R::profile && x.state.body.faces.empty());
    const Ran y = run("    profile rect(center: (0, 0), size: (0, 5))\n    height 0\n");
    CAD_CHECK(failed(y, R::profile, "profile", 5) && y.r.profile == m::ProfileError::not_positive && y.r.expr != 0u);
    const Ran z = run("    profile polygon((0, 0), (1, 0))\n    height 0\n");
    CAD_CHECK(failed(z, R::profile, "profile", 5) && z.r.profile != m::ProfileError::none &&
              z.r.profile != m::ProfileError::unknown_shape);
    for (const char* shape : {"ellipse(1, 2)", "circle(center: (0, 0), diameter: 10)", "slot(center: (0, 0), size: (20, 5))"}) {
      const Ran w = run("    profile " + std::string(shape) + "\n    height 5\n");
      CAD_CHECK(failed(w, R::profile, "profile", 5) && w.r.profile == m::ProfileError::unknown_shape);
    }
  }
  // The height: missing (at the op), not positive, not a length.
  {
    const Ran x = run("    profile rect(center: (0, 0), size: (10, 5))\n    corner_radius 1\n");
    CAD_CHECK(failed(x, R::argument, "op", 4) && x.r.arg == A::missing);
    const Ran y = run("    profile rect(center: (0, 0), size: (10, 5))\n    height 0\n    corner_radius 1\n");
    CAD_CHECK(failed(y, R::argument, "height", 6) && y.r.arg == A::not_positive && y.r.expr != 0u);
    const Ran z = run("    profile rect(center: (0, 0), size: (10, 5))\n    height 30deg\n");
    CAD_CHECK(failed(z, R::argument, "height", 6) && z.r.arg == A::not_length);
  }
  // corner_radius is not cut yet: refused at its statement, whatever it says.
  for (const char* cr : {"    corner_radius 1\n", "    corner_radius\n", "    corner_radius 1\n    corner_radius 2\n"}) {
    const Ran x = run("    profile rect(center: (0, 0), size: (10, 5))\n    height 5\n" + std::string(cr));
    CAD_CHECK(x.parsed && x.r.error == R::argument && x.r.arg == A::bad_form && x.r.expr == 0u && x.state.body.faces.empty());
    CAD_CHECK(x.tree.statements[x.r.stmt].keyword == "corner_radius");
  }
  CAD_CHECK(failed(run("    profile rect(center: (0, 0), size: (10, 5))\n    height 5\n    corner_radius 1\n"), R::argument,
                   "corner_radius", 7));
  // The solid's own errors, at the op: a polygon that crosses itself, a height below the tolerance.
  {
    const Ran x = run("    profile polygon((0, 0), (10, 10), (10, 0), (0, 10))\n    height 5\n");
    CAD_CHECK(failed(x, R::op, "op", 4) && x.r.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::ring));
    const Ran y = run("    profile rect(center: (0, 0), size: (10, 5))\n    height 0.0000001\n");
    CAD_CHECK(failed(y, R::op, "op", 4) && y.r.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::prism));
  }
  // onto_body is the last ExtrudeError.
  CAD_CHECK(static_cast<int>(cad::ops::ExtrudeError::onto_body) == static_cast<int>(cad::ops::ExtrudeError::prism) + 1);
}
