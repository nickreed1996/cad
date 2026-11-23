// run_pocket_circle_test.cpp — acceptance tests for T-207: run_pocket with `profile circle(...)`
// (cad/model/run_pocket.hpp; SPEC §4.2.4; docs/algorithms/naming.md: a round pocket's faces are
// <op>.floor and <op>.wall).
//
// - a round pocket in the milled top: names (the wall first, then the floor, the order the faces are
//   made in), topology, the floor's height, the wall's radius;
// - from the side (-Y): the centre is in the setup plane's u, v;
// - errors, each leaving the state unchanged: a circle that does not read (bad_args, not_positive),
//   another shape (unknown_shape, as before), a corner_radius statement next to a circle (argument,
//   bad_form, at that statement), a circle that leaves the face (recess);
// - rect pockets are as they were (rounded and square).
#include "cad/model/run_pocket.hpp"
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
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace ops = cad::ops;
namespace t = cad::topo;
using Names = std::vector<std::string>;

namespace {

const double kTol = 1e-6;

struct Parsed {
  l::SyntaxTree tree;
  m::ParamsResult params;
  m::FileUnits units;
  m::SetupsResult setups;
  m::OpsResult ops;
  bool ok = false;
};

Parsed parse(std::string_view src) {
  Parsed p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), p.tree, d) || p.tree.statements.empty()) return p;
  const l::StmtId part = p.tree.root;
  p.params = m::collect_params(p.tree, part);
  p.units = m::file_units(p.tree, part);
  p.setups = m::collect_setups(p.tree, part);
  p.ops = m::collect_ops(p.tree, part);
  p.ok = p.params.error == m::ParamError::none && p.units.error == m::UnitsError::none &&
         p.setups.error == m::SetupsError::none && p.ops.error == m::OpsError::none;
  return p;
}

m::OpContext context(const Parsed& p) {
  m::OpContext c;
  c.tree = &p.tree;
  c.params = std::span<const m::Param>(p.params.params.data(), p.params.params.size());
  c.file_factor = p.units.factor;
  c.setups = std::span<const m::SetupRecord>(p.setups.setups.data(), p.setups.setups.size());
  c.tol = kTol;
  return c;
}

// The stock after SPEC §0's top_face (ops[0] of every file below).
m::PartState milled(const Parsed& p, const m::OpContext& ctx) {
  m::PartState s = m::stock_state(ops::make_stock({100.0, 60.0, 20.0}, kTol).body);
  const m::RunResult r = m::run_face_mill(s, ctx, p.ops.ops[0]);
  if (r.error != m::RunError::none) s.names.clear();
  return s;
}

const char* kHead =
    "part \"plate\" {\n"                                      // 1
    "  units mm\n"                                            // 2
    "  param dia = 12mm\n"                                    // 3
    "  process mill_3axis { stock block(100, 60, 20) }\n"     // 4
    "  setup top { access +Z }\n"                             // 5
    "  setup front { access -Y }\n"                           // 6
    "  op face_mill \"top_face\" {\n"                         // 7
    "    setup top\n"                                         // 8
    "    depth 1\n"                                           // 9
    "  }\n";                                                  // 10

const Names kMilled = {"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                       "top_face.floor"};

// The op block `op pocket "seat" { <lines> }` after kHead; the op statement is on line 11.
std::string with_pocket(const std::string& lines) {
  return std::string(kHead) + "  op pocket \"seat\" {\n" + lines + "  }\n}\n";
}

struct Ran {
  m::RunResult r;
  m::PartState s;
  bool unchanged = false;
  Parsed p;
};

Ran run(const std::string& lines) {
  Ran out;
  out.p = parse(with_pocket(lines));
  CAD_REQUIRE(out.p.ok && out.p.ops.ops.size() == 2u);
  const m::OpContext ctx = context(out.p);
  out.s = milled(out.p, ctx);
  CAD_REQUIRE(out.s.names == kMilled);
  const std::size_t faces = out.s.body.faces.size();
  out.r = m::run_pocket(out.s, ctx, out.p.ops.ops[1]);
  out.unchanged = out.s.names == kMilled && out.s.body.faces.size() == faces;
  return out;
}

std::uint32_t line_of(const Ran& x) { return x.p.tree.statements[x.r.stmt].line; }

}  // namespace

CAD_TEST(round_pocket_from_the_top) {
  const Ran x = run("    setup top\n    profile circle(center: (50, 30), diameter: dia)\n    depth 8\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(x.r.op_error == 0u && x.r.stmt == 0u && x.r.expr == 0u && x.r.arg == m::ArgError::none &&
            x.r.profile == m::ProfileError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  const Names want = {"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                      "top_face.floor", "seat.wall", "seat.floor"};
  CAD_CHECK(x.s.names == want);
  CAD_REQUIRE(x.s.body.faces.size() == want.size());
  // The floor is 8 below the milled top (z = 19 - 8); the wall is a cylinder of radius 6 about (50, 30).
  const t::Face& floor = x.s.body.faces[7];
  CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(std::fabs(x.s.body.planes[floor.surface.index].origin.z - 11.0) < 1e-12);
  const t::Face& wall = x.s.body.faces[6];
  CAD_REQUIRE(wall.surface.kind == t::SurfaceKind::cylinder);
  const auto& cyl = x.s.body.cylinders[wall.surface.index];
  CAD_CHECK(std::fabs(cyl.radius - 6.0) < 1e-12);
  CAD_CHECK(std::fabs(cyl.frame.origin.x - 50.0) < 1e-12 && std::fabs(cyl.frame.origin.y - 30.0) < 1e-12);
  CAD_CHECK(x.s.body.cylinders.size() == 1u);
}

CAD_TEST(round_pocket_from_the_side) {
  // From -Y the profile's u, v are part x, z (D-012): a pocket of diameter 6 at x = 20, z = 10, 5 deep.
  const Ran x = run("    setup front\n    profile circle(diameter: 6, center: (20, 10))\n    depth 5\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_CHECK((x.s.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                                "top_face.floor", "seat.wall", "seat.floor"}));
  const t::Face& floor = x.s.body.faces[7];
  CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(std::fabs(x.s.body.planes[floor.surface.index].origin.y - 5.0) < 1e-12);
  const t::Face& wall = x.s.body.faces[6];
  CAD_REQUIRE(wall.surface.kind == t::SurfaceKind::cylinder);
  const auto& cyl = x.s.body.cylinders[wall.surface.index];
  CAD_CHECK(std::fabs(cyl.radius - 3.0) < 1e-12);
  CAD_CHECK(std::fabs(cyl.frame.origin.x - 20.0) < 1e-12 && std::fabs(cyl.frame.origin.z - 10.0) < 1e-12);
}

CAD_TEST(profile_errors) {
  // A circle that does not read: read_circle's error, statement and node.
  Ran x = run("    setup top\n    profile circle(center: (50, 30), radius: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Call);
  x = run("    setup top\n    profile circle(center: (50, 30), diameter: 0)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_positive && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Number);
  x = run("    setup top\n    profile circle(center: 50, diameter: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_pair && x.unchanged);
  // Another shape is still unknown; a rect that does not read is still the rect's error.
  x = run("    setup top\n    profile polygon(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::unknown_shape && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Call);
  x = run("    setup top\n    profile rect(center: (50, 30), diameter: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  x = run("    setup top\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::missing && x.unchanged);
  // The setup is still read first, the depth after the profile.
  x = run("    setup nowhere\n    profile circle(center: 50, diameter: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::setup && x.unchanged);
  x = run("    setup top\n    profile circle(center: (50, 30), diameter: 6)\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::missing && x.unchanged);
}

CAD_TEST(corner_radius_with_a_circle) {
  // A circle has no corners: the statement is refused where it stands.
  Ran x = run("    setup top\n    profile circle(center: (50, 30), diameter: 12)\n    depth 8\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::bad_form && x.unchanged);
  CAD_CHECK(line_of(x) == 15u && x.r.expr == 0u);
  // A corner_radius that does not read is reported as itself, as for a rect.
  x = run("    setup top\n    profile circle(center: (50, 30), diameter: 12)\n    depth 8\n    corner_radius 0\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::not_positive && x.unchanged);
  CAD_CHECK(line_of(x) == 15u && x.r.expr != 0u);
  // A bad depth comes before the corner_radius.
  x = run("    setup top\n    profile circle(center: (50, 30), diameter: 12)\n    depth 0\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::not_positive && line_of(x) == 14u);
}

CAD_TEST(recess_errors) {
  // The circle leaves the top face (centre 3 from the edge, radius 6): refused, not approximated.
  Ran x = run("    setup top\n    profile circle(center: (3, 30), diameter: 12)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.r.op_error != 0u && x.unchanged);
  CAD_CHECK(line_of(x) == 11u && x.r.expr == 0u);
  // Deeper than the part.
  x = run("    setup top\n    profile circle(center: (50, 30), diameter: 12)\n    depth 19\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.r.op_error != 0u && x.unchanged);
}

CAD_TEST(rect_pockets_as_before) {
  Ran x = run("    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(x.s.names.size() == 15u && x.s.names[6] == "seat.floor" && x.s.names[7] == "seat.wall[-Y]" &&
            x.s.names[8] == "seat.corner[+X-Y]");
  x = run("    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK((x.s.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                                "top_face.floor", "seat.floor", "seat.wall[-Y]", "seat.wall[+X]", "seat.wall[+Y]",
                                "seat.wall[-X]"}));
}
