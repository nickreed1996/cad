// run_revolve_test.cpp — acceptance tests for T-284: run_revolve (cad/model/run_revolve.hpp), the
// runner of `op revolve` (D-021): a stair profile turned about an axis makes a stepped shaft.
//
// - the shaft of the decision's example about Z (the default) and with `axis Z` written out: the
//   faces in order with their names, where the solid is, a valid body with the cylinders' volume;
// - about X and about Y; a profile listed from its top; a profile that starts off z = 0; units;
// - errors, each with the state unchanged: onto a body, a patterned name, the axis statement, the
//   profile reader's own, every way a profile is no stair (reported at the profile statement), in
//   that order.
#include "cad/model/run_revolve.hpp"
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

const char* const kShaft = "    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n";
const double kShaftVolume = kPi * (100.0 * 20.0 + 36.0 * 30.0);

}  // namespace

CAD_TEST(the_shaft_about_z) {
  for (const char* axis : {"", "    axis Z\n"}) {
    const Run x = run(std::string(axis) + kShaft);
    CAD_REQUIRE(built(x, kShaftVolume));
    CAD_CHECK(x.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.shoulder[1]", "shaft.side[2]", "shaft.end"}));
    const t::Body& b = x.state.body;
    CAD_CHECK(spans(b, 2, 0, 50) && spans(b, 1, 0, 0) && spans(b, 0, 6, 10));   // every vertex is on the X ray
    CAD_REQUIRE(b.cylinders.size() == 2u);
    CAD_CHECK(near(b.cylinders[0].radius, 10.0) && near(b.cylinders[1].radius, 6.0));
    CAD_CHECK(near(b.cylinders[0].frame.normal.z, 1.0) && near(b.cylinders[1].frame.origin.z, 20.0));
  }
  // The axis statement may come after the profile.
  CAD_CHECK(built(run(std::string(kShaft) + "    axis Z\n"), kShaftVolume));
}

CAD_TEST(other_axes_and_other_lists) {
  {  // about X: z of the profile runs along X
    const Run x = run(std::string("    axis X\n") + kShaft);
    CAD_REQUIRE(built(x, kShaftVolume));
    CAD_CHECK(spans(x.state.body, 0, 0, 50) && near(x.state.body.cylinders[0].frame.normal.x, 1.0));
    CAD_CHECK(x.state.names[1] == "shaft.start" && x.state.names[4] == "shaft.end");
  }
  {  // about Y
    const Run x = run(std::string("    axis Y\n") + kShaft);
    CAD_REQUIRE(built(x, kShaftVolume));
    CAD_CHECK(spans(x.state.body, 1, 0, 50) && near(x.state.body.cylinders[0].frame.normal.y, 1.0));
  }
  {  // listed from the top: the same shaft, step 1 still the lower one
    const Run x = run("    profile polygon((0, 50), (6, 50), (6, 20), (10, 20), (10, 0), (0, 0))\n");
    CAD_REQUIRE(built(x, kShaftVolume));
    CAD_CHECK(near(x.state.body.cylinders[0].radius, 10.0) && spans(x.state.body, 2, 0, 50));
  }
  {  // a profile that starts at z = -15: the shaft starts there; a parameter in a point
    const Run x = run("    profile polygon((0, -15), (d / 2, -15), (d / 2, 5), (0, 5))\n");
    CAD_REQUIRE(built(x, kPi * 36.0 * 20.0));
    CAD_CHECK(spans(x.state.body, 2, -15, 5));
    CAD_CHECK(x.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.end"}));
    const Run y = run("    axis X\n    profile polygon((0, -15), (d / 2, -15), (d / 2, 5), (0, 5))\n");
    CAD_REQUIRE(built(y, kPi * 36.0 * 20.0));
    CAD_CHECK(spans(y.state.body, 0, -15, 5));
  }
  {  // inches
    const Run x = run("    profile polygon((0, 0), (1, 0), (1, 2), (0, 2))\n", "in");
    CAD_REQUIRE(built(x, kPi * 25.4 * 25.4 * 50.8));
  }
  {  // a groove: four steps, three shoulders
    const Run x = run("    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 25), (12, 25), (12, 33), (4, 33), (4, 63), (0, 63))\n");
    CAD_REQUIRE(built(x, kPi * (100.0 * 20 + 36.0 * 5 + 144.0 * 8 + 16.0 * 30)));
    CAD_CHECK(x.state.names == Names({"shaft.side[1]", "shaft.start", "shaft.shoulder[1]", "shaft.side[2]", "shaft.shoulder[2]",
                                      "shaft.side[3]", "shaft.shoulder[3]", "shaft.side[4]", "shaft.end"}));
  }
}

CAD_TEST(argument_errors) {
  // Onto a body: the revolve starts a part, it does not add to one. Reported first of all.
  CAD_CHECK(refused(run("    axis Q\n", "mm", "shaft", true), R::onto_body, "op", 4, 6));
  CAD_CHECK(refused(run(kShaft, "mm", "shaft[1..2]", true), R::onto_body, "op", 4, 6));
  // A name with a range.
  CAD_CHECK(failed(run(kShaft, "mm", "shaft[1..2]"), m::RunError::count, "op", 4));
  // The axis statement.
  {
    const Run a = run(std::string("    axis Q\n") + kShaft);
    CAD_CHECK(failed(a, m::RunError::argument, "axis", 5) && a.r.arg == m::ArgError::bad_form && a.r.expr != 0u);
    const Run b = run(std::string("    axis\n") + kShaft);
    CAD_CHECK(failed(b, m::RunError::argument, "axis", 5) && b.r.arg == m::ArgError::bad_form && b.r.expr == 0u);
    const Run c = run(std::string("    axis X Y\n") + kShaft);
    CAD_CHECK(failed(c, m::RunError::argument, "axis", 5) && c.r.arg == m::ArgError::bad_form);
    const Run d = run(std::string("    axis \"Z\"\n") + kShaft);
    CAD_CHECK(failed(d, m::RunError::argument, "axis", 5) && d.r.arg == m::ArgError::bad_form && d.r.expr == 0u);
    const Run e = run(std::string("    axis z\n") + kShaft);
    CAD_CHECK(failed(e, m::RunError::argument, "axis", 5) && e.r.expr != 0u);
    const Run f = run(std::string("    axis X\n    axis Y\n") + kShaft);
    CAD_CHECK(failed(f, m::RunError::argument, "axis", 6) && f.r.arg == m::ArgError::duplicate);
  }
  // The profile reader's own errors: missing, another shape, a malformed polygon.
  {
    const Run a = run("    axis Z\n");
    CAD_CHECK(failed(a, m::RunError::profile, "op", 4) && a.r.profile == m::ProfileError::missing);
    const Run b = run("    profile rect(center: (5, 5), size: (10, 10))\n");
    CAD_CHECK(failed(b, m::RunError::profile, "profile", 5) && b.r.profile == m::ProfileError::unknown_shape);
    const Run c = run("    profile polygon((0, 0), (10, 0))\n");
    CAD_CHECK(failed(c, m::RunError::profile, "profile", 5) && c.r.profile != m::ProfileError::none);
  }
  // The axis is judged before the profile.
  CAD_CHECK(failed(run("    profile ring(1)\n    axis Q\n"), m::RunError::argument, "axis", 6));
}

CAD_TEST(profiles_that_are_no_stair) {
  const auto no = [](std::string_view pts, R e) {
    return refused(run("    axis Z\n    profile polygon(" + std::string(pts) + ")\n"), e, "profile", 6);
  };
  CAD_CHECK(no("(0, 0), (10, 0), (0, 20)", R::too_few));
  CAD_CHECK(no("(1, 0), (10, 0), (10, 20), (0, 20)", R::off_axis));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (3, 20)", R::off_axis));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (5, 20), (5, 0.0000005), (0, 0.0000005)", R::no_length));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (6, 12), (6, 40), (0, 40)", R::backwards));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 8), (10, 20), (0, 20)", R::no_corner));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (6, 20), (6, 12), (3, 12), (3, 50), (0, 50)", R::backwards));
  CAD_CHECK(no("(0, 0), (10, 0), (10, 20), (-4, 20), (-4, 30), (0, 30)", R::bad_radius));
  // The values are fixed: the report prints them from a table.
  CAD_CHECK(static_cast<int>(R::none) == 0 && static_cast<int>(R::onto_body) == 1 && static_cast<int>(R::too_few) == 2 &&
            static_cast<int>(R::bad_point) == 3 && static_cast<int>(R::off_axis) == 4 && static_cast<int>(R::no_length) == 5 &&
            static_cast<int>(R::taper) == 6 && static_cast<int>(R::not_stair) == 7 && static_cast<int>(R::backwards) == 8 &&
            static_cast<int>(R::bad_radius) == 9 && static_cast<int>(R::solid) == 10);
}
