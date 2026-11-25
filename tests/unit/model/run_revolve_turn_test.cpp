// run_revolve_turn_test.cpp — acceptance tests for T-294: run_revolve (cad/model/run_revolve.hpp)
// reads its profile with turn_sections and builds it with make_turned_solid, so a profile may have
// slanted edges: tapers and chamfers (D-022, D-023).
//
// - a shaft with a chamfer at each end: three walls and no shoulder, the names from turned_roles;
// - tapers between shoulders, about Z and about X; a profile listed from its top;
// - a stair builds exactly as before: the same names, the same faces;
// - errors at the profile statement, the state unchanged: a point that is no corner (value 11), an
//   undercut, a wall that reaches the axis; the old values keep their numbers.
#include "cad/model/run_revolve.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using Names = std::vector<std::string>;
using R = m::RevolveError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;

struct Run {
  l::SyntaxTree tree;
  m::PartState state;
  m::RunResult r;
  bool ok = false;
};

// `op revolve "shaft" {` is line 4 and `body` starts on line 5. With `onto` the part already has
// a body (a stock block) when the op runs.
Run run(std::string_view body, std::string_view units = "mm", std::string_view name = "shaft", bool onto = false) {
  Run x;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n  param d = 12\n  op revolve \"" +
                          std::string(name) + "\" {\n" + std::string(body) + "  }\n}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), x.tree, d) || x.tree.statements.empty()) return x;
  const m::ParamsResult params = m::collect_params(x.tree, x.tree.root);
  const m::FileUnits fu = m::file_units(x.tree, x.tree.root);
  const m::OpsResult ol = m::collect_ops(x.tree, x.tree.root);
  if (params.error != m::ParamError::none || fu.error != m::UnitsError::none || ol.error != m::OpsError::none ||
      ol.ops.size() != 1u)
    return x;
  m::OpContext ctx;
  ctx.tree = &x.tree;
  ctx.params = std::span<const m::Param>(params.params.data(), params.params.size());
  ctx.file_factor = fu.factor;
  ctx.tol = kTol;
  if (onto) x.state = m::stock_state(cad::ops::make_stock({10.0, 10.0, 10.0}, kTol).body);
  x.r = m::run_revolve(x.state, ctx, ol.ops[0]);
  x.ok = true;
  return x;
}

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) < eps; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

bool built(const Run& x, double exact) {
  if (!x.ok || x.r.error != m::RunError::none || x.state.names.size() != x.state.body.faces.size()) return false;
  if (!t::check_topology(x.state.body).empty() || !t::check_geometry(x.state.body).empty()) return false;
  const double v = volume(x.state.body);
  return v > 0.0 && std::fabs(v - exact) < 1e-4 * exact;
}

// The smallest and largest vertex coordinate along axis k.
bool spans(const t::Body& b, int k, double lo, double hi) {
  double mn = 1e300, mx = -1e300;
  for (const t::Vertex& v : b.vertices) {
    const double c = k == 0 ? v.point.x : (k == 1 ? v.point.y : v.point.z);
    if (c < mn) mn = c;
    if (c > mx) mx = c;
  }
  return near(mn, lo) && near(mx, hi);
}

// A failure at the statement `keyword` on `line`, the state untouched (empty unless `onto`).
bool failed(const Run& x, m::RunError e, std::string_view keyword, std::uint32_t line, std::size_t faces = 0) {
  if (!x.ok || x.r.error != e || x.r.stmt >= x.tree.statements.size()) return false;
  const l::Statement& s = x.tree.statements[x.r.stmt];
  return s.keyword == keyword && s.line == line && x.state.body.faces.size() == faces && x.state.names.size() == faces;
}

bool refused(const Run& x, R e, std::string_view keyword, std::uint32_t line, std::size_t faces = 0) {
  return failed(x, m::RunError::op, keyword, line, faces) && x.r.op_error == static_cast<std::uint8_t>(e) &&
         x.r.instance == 0u;
}

double frustums(std::initializer_list<std::array<double, 3>> s) {
  double v = 0.0;
  for (const std::array<double, 3>& x : s) v += kPi * x[2] * (x[0] * x[0] + x[0] * x[1] + x[1] * x[1]) / 3.0;
  return v;
}

std::size_t count(const t::Body& b, t::SurfaceKind k) {
  std::size_t n = 0;
  for (const t::Face& f : b.faces) n += (f.alive && f.surface.kind == k) ? 1u : 0u;
  return n;
}

}  // namespace

CAD_TEST(a_chamfered_shaft) {
  const Run x = run("    profile polygon((0, -1), (9, -1), (10, 0), (10, 20), (9, 21), (0, 21))\n");
  CAD_REQUIRE(built(x, frustums({{9, 10, 1}, {10, 10, 20}, {10, 9, 1}})));
  CAD_CHECK(x.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.side[2]", "shaft.side[3]", "shaft.end"}));
  const t::Body& b = x.state.body;
  CAD_CHECK(count(b, t::SurfaceKind::cone) == 2u && count(b, t::SurfaceKind::cylinder) == 1u &&
            count(b, t::SurfaceKind::plane) == 2u);
  CAD_CHECK(b.faces[0].surface.kind == t::SurfaceKind::cone && b.faces[2].surface.kind == t::SurfaceKind::cylinder);
  // The profile's z is the part's z: the shaft starts at -1. Its vertices are on the rims.
  CAD_CHECK(spans(b, 2, -1.0, 21.0) && spans(b, 0, 9.0, 10.0));
}

CAD_TEST(tapers_between_shoulders) {
  const char* const pts = "(0, 0), (10, 0), (10, 20), (6, 20), (8, 30), (8, 35), (12, 35), (4, 45), (0, 45)";
  const double exact = frustums({{10, 10, 20}, {6, 8, 10}, {8, 8, 5}, {12, 4, 10}});
  const Names names = {"lathe.side[1]", "lathe.start", "lathe.shoulder[1]", "lathe.side[2]",
                       "lathe.side[3]", "lathe.shoulder[3]", "lathe.side[4]", "lathe.end"};
  {
    const Run x = run("    axis Z\n    profile polygon(" + std::string(pts) + ")\n", "mm", "lathe");
    CAD_REQUIRE(built(x, exact));
    CAD_CHECK(x.state.names == names && spans(x.state.body, 2, 0.0, 45.0));
    CAD_CHECK(count(x.state.body, t::SurfaceKind::cone) == 2u && count(x.state.body, t::SurfaceKind::cylinder) == 2u);
  }
  {  // about X: the same solid lying along x
    const Run x = run("    axis X\n    profile polygon(" + std::string(pts) + ")\n", "mm", "lathe");
    CAD_REQUIRE(built(x, exact));
    CAD_CHECK(x.state.names == names && spans(x.state.body, 0, 0.0, 45.0) && spans(x.state.body, 2, 0.0, 0.0));
  }
  {  // listed from its top: the same solid, the same names
    const Run x = run("    profile polygon((0, 45), (4, 45), (12, 35), (8, 35), (8, 30), (6, 20), (10, 20), (10, 0), (0, 0))\n", "mm", "lathe");
    CAD_REQUIRE(built(x, exact));
    CAD_CHECK(x.state.names == names);
  }
  {  // an inch file: the numbers are inches
    const Run x = run("    profile polygon((0, 0), (1, 0), (0.5, 2), (0, 2))\n", "in");
    CAD_REQUIRE(built(x, frustums({{25.4, 12.7, 50.8}})));
    CAD_CHECK(x.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.end"}));
  }
}

CAD_TEST(a_stair_builds_as_before) {
  const Run x = run("    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 25), (12, 25), (12, 33), (4, 33), (4, 63), (0, 63))\n");
  CAD_REQUIRE(built(x, kPi * (100.0 * 20.0 + 36.0 * 5.0 + 144.0 * 8.0 + 16.0 * 30.0)));
  CAD_CHECK(x.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.shoulder[1]", "shaft.side[2]", "shaft.shoulder[2]",
                                    "shaft.side[3]", "shaft.shoulder[3]", "shaft.side[4]", "shaft.end"}));
  CAD_CHECK(count(x.state.body, t::SurfaceKind::cone) == 0u && count(x.state.body, t::SurfaceKind::cylinder) == 4u);
}

CAD_TEST(profiles_that_are_refused) {
  const auto no = [](std::string_view pts, R e) {
    return refused(run("    axis Z\n    profile polygon(" + std::string(pts) + ")\n"), e, "profile", 6);
  };
  // A point that is no corner: two axial edges in a row, two radial ones, one cone written as two.
  CAD_CHECK(no("(0, 0), (10, 0), (10, 8), (10, 20), (0, 20)", R::no_corner));
  CAD_CHECK(no("(0, 0), (5, 0), (10, 0), (10, 20), (0, 20)", R::no_corner));
  CAD_CHECK(no("(0, 0), (4, 0), (6, 5), (8, 10), (0, 10)", R::no_corner));
  // An undercut, straight or slanted.
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (6, 20), (6, 12), (3, 12), (3, 50), (0, 50)", R::backwards));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (6, 12), (6, 40), (0, 40)", R::backwards));
  // A wall that reaches the axis: a cone's tip.
  CAD_CHECK(no("(0, 0), (5, 9), (5, 12), (0, 12)", R::bad_radius));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (-4, 20), (-4, 30), (0, 30)", R::bad_radius));
  // The older ones.
  CAD_CHECK(no("(0, 0), (10, 0), (0, 20)", R::too_few));
  CAD_CHECK(no("(1, 0), (10, 0), (10, 20), (0, 20)", R::off_axis));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (5, 20), (5, 0.0000005), (0, 0.0000005)", R::no_length));
  // Onto a body the op is refused before its profile is looked at.
  CAD_CHECK(refused(run("    profile polygon((0, 0), (10, 0), (10, 8), (10, 20), (0, 20))\n", "mm", "shaft", true), R::onto_body, "op", 4, 6));
  // The values are fixed: the report prints them from a table. no_corner is appended.
  CAD_CHECK(static_cast<int>(R::none) == 0 && static_cast<int>(R::onto_body) == 1 && static_cast<int>(R::too_few) == 2 &&
            static_cast<int>(R::bad_point) == 3 && static_cast<int>(R::off_axis) == 4 && static_cast<int>(R::no_length) == 5 &&
            static_cast<int>(R::taper) == 6 && static_cast<int>(R::not_stair) == 7 && static_cast<int>(R::backwards) == 8 &&
            static_cast<int>(R::bad_radius) == 9 && static_cast<int>(R::solid) == 10 && static_cast<int>(R::no_corner) == 11);
}
