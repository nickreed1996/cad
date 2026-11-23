// run_pocket_slot_test.cpp — acceptance tests for T-214: run_pocket with `profile slot(...)`
// (cad/model/run_pocket.hpp; SPEC §4.2.4; docs/algorithms/naming.md: a slot pocket's faces are
// <op>.wall[<side>], <op>.end[<side>] and <op>.floor).
//
// - a slot pocket in the milled top, long in x and long in y: names (the floor first, then the four
//   walls, each named by where it is), topology, the floor's height, the ends' radius and axes;
// - from the side (-Y): the centre and size are in the setup plane's u, v;
// - errors, each leaving the state unchanged: a slot that does not read (bad_args, not_positive),
//   a shape no reader takes (unknown_shape), a corner_radius statement next to a slot (argument,
//   bad_form, at that statement), a square or a slot that leaves the face (recess);
// - rect and circle pockets are as they were;
// - through build_part and the checks: a narrow deep slot fails the corner rules at its ends.
#include "cad/model/run_pocket.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/corner_rules.hpp"
#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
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

// The names of the faces a slot pocket appended, sorted.
Names sorted_new(const Names& names) {
  Names out(names.begin() + 6, names.end());
  std::sort(out.begin(), out.end());
  return out;
}

}  // namespace

CAD_TEST(slot_from_the_top) {
  const Ran x = run("    setup top\n    profile slot(center: (50, 30), size: (40, dia))\n    depth 8\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(x.r.op_error == 0u && x.r.stmt == 0u && x.r.expr == 0u && x.r.arg == m::ArgError::none &&
            x.r.profile == m::ProfileError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_REQUIRE(x.s.names.size() == 11u && x.s.body.faces.size() == 11u);
  for (std::size_t k = 0; k < kMilled.size(); ++k) CAD_CHECK(x.s.names[k] == kMilled[k]);
  CAD_CHECK((sorted_new(x.s.names) ==
             Names{"seat.end[+X]", "seat.end[-X]", "seat.floor", "seat.wall[+Y]", "seat.wall[-Y]"}));
  // The floor is the first face made, 8 below the milled top; the four walls follow.
  CAD_CHECK(x.s.names[6] == "seat.floor");
  const t::Face& floor = x.s.body.faces[6];
  CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(std::fabs(x.s.body.planes[floor.surface.index].origin.z - 11.0) < 1e-12);
  // Each end is a cylinder of radius 6 about (36, 30) or (64, 30), named by where it is.
  std::size_t ends = 0;
  for (std::size_t f = 7; f < 11; ++f) {
    const t::Face& face = x.s.body.faces[f];
    if (face.surface.kind == t::SurfaceKind::plane) {
      const double y = x.s.body.planes[face.surface.index].origin.y;
      CAD_CHECK(x.s.names[f] == (y > 30.0 ? "seat.wall[+Y]" : "seat.wall[-Y]"));
      CAD_CHECK(std::fabs(std::fabs(y - 30.0) - 6.0) < 1e-12);
      continue;
    }
    CAD_REQUIRE(face.surface.kind == t::SurfaceKind::cylinder);
    const auto& cyl = x.s.body.cylinders[face.surface.index];
    CAD_CHECK(std::fabs(cyl.radius - 6.0) < 1e-12 && std::fabs(cyl.frame.origin.y - 30.0) < 1e-12);
    CAD_CHECK(std::fabs(std::fabs(cyl.frame.origin.x - 50.0) - 14.0) < 1e-12);
    CAD_CHECK(x.s.names[f] == (cyl.frame.origin.x > 50.0 ? "seat.end[+X]" : "seat.end[-X]"));
    ++ends;
  }
  CAD_CHECK(ends == 2u);
}

CAD_TEST(slot_long_in_y) {
  const Ran x = run("    setup top\n    profile slot(size: (8, 30), center: (20, 30))\n    depth 3\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_REQUIRE(x.s.names.size() == 11u);
  CAD_CHECK((sorted_new(x.s.names) ==
             Names{"seat.end[+Y]", "seat.end[-Y]", "seat.floor", "seat.wall[+X]", "seat.wall[-X]"}));
  CAD_CHECK(x.s.names[6] == "seat.floor");
}

CAD_TEST(slot_from_the_side) {
  // From -Y the profile's u, v are part x, z (D-012): a slot 30 long in x and 6 wide in z at x = 50,
  // z = 10, 5 deep.
  const Ran x = run("    setup front\n    profile slot(center: (50, 10), size: (30, 6))\n    depth 5\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_REQUIRE(x.s.names.size() == 11u);
  CAD_CHECK((sorted_new(x.s.names) ==
             Names{"seat.end[+X]", "seat.end[-X]", "seat.floor", "seat.wall[+Z]", "seat.wall[-Z]"}));
  const t::Face& floor = x.s.body.faces[6];
  CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(std::fabs(x.s.body.planes[floor.surface.index].origin.y - 5.0) < 1e-12);
  // Long in z: ends ±Z.
  const Ran y = run("    setup front\n    profile slot(center: (50, 10), size: (6, 12))\n    depth 5\n");
  CAD_REQUIRE(y.r.error == m::RunError::none);
  CAD_CHECK((sorted_new(y.s.names) ==
             Names{"seat.end[+Z]", "seat.end[-Z]", "seat.floor", "seat.wall[+X]", "seat.wall[-X]"}));
}

CAD_TEST(profile_errors) {
  // A slot that does not read: read_slot's error, statement and node.
  Ran x = run("    setup top\n    profile slot(center: (50, 30), width: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Call);
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 0))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_positive && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Number);
  x = run("    setup top\n    profile slot(center: 50, size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_pair && x.unchanged);
  // A shape no reader takes is still unknown, at the call; the others' errors are still their own.
  x = run("    setup top\n    profile ellipse(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::unknown_shape && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Call);
  x = run("    setup top\n    profile circle(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  x = run("    setup top\n    profile rect(center: (50, 30), diameter: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  x = run("    setup top\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::missing && x.unchanged);
  // The setup is still read first, the depth after the profile.
  x = run("    setup nowhere\n    profile slot(center: 50, size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::setup && x.unchanged);
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::missing && x.unchanged);
}

CAD_TEST(corner_radius_with_a_slot) {
  // A slot's ends are half circles of its width: a corner_radius has nothing to say.
  Ran x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::bad_form && x.unchanged);
  CAD_CHECK(line_of(x) == 15u && x.r.expr == 0u);
  // A corner_radius that does not read is reported as itself.
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 0\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::not_positive && x.unchanged);
  CAD_CHECK(line_of(x) == 15u && x.r.expr != 0u);
  // A bad depth comes before the corner_radius.
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n    depth 0\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::not_positive && line_of(x) == 14u);
}

CAD_TEST(recess_errors) {
  // A square is a circle, not a slot: the ring refuses it (RecessOpError::ring).
  Ran x = run("    setup top\n    profile slot(center: (50, 30), size: (12, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.unchanged);
  CAD_CHECK(x.r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::ring));
  CAD_CHECK(line_of(x) == 11u && x.r.expr == 0u);
  // The slot leaves the top face: refused, not approximated.
  x = run("    setup top\n    profile slot(center: (85, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.unchanged);
  CAD_CHECK(x.r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::placement));
  // Deeper than the part.
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n    depth 19\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.r.op_error != 0u && x.unchanged);
}

CAD_TEST(other_pockets_as_before) {
  Ran x = run("    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(x.s.names.size() == 15u && x.s.names[6] == "seat.floor" && x.s.names[7] == "seat.wall[-Y]" &&
            x.s.names[8] == "seat.corner[+X-Y]");
  x = run("    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(x.s.names.size() == 11u && x.s.names[6] == "seat.floor" && x.s.names[7] == "seat.wall[-Y]");
  x = run("    setup top\n    profile circle(center: (50, 30), diameter: 12)\n    depth 8\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK((x.s.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                                "top_face.floor", "seat.wall", "seat.floor"}));
}

CAD_TEST(built_and_checked) {
  // The whole file through build_part, then the corner rules: a slot 2 wide and 18 deep cannot be
  // milled, and the rules say so at both ends.
  const std::string src = std::string(kHead) +
                          "  op pocket \"key\" {\n    setup top\n"
                          "    profile slot(center: (50, 30), size: (20, 2))\n    depth 18\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  const m::BuildResult b = m::build_part(tree, tree.root, kTol);
  CAD_REQUIRE(b.error == m::BuildError::none);
  CAD_CHECK(b.state.names.size() == 11u && b.state.names[6] == "key.floor");
  const std::vector<cad::check::CheckResult> r =
      cad::check::corner_results(b.state.body, b.state.names, cad::math::Vec3{0.0, 0.0, 1.0}, cad::check::RuleSet{});
  // Two ends, two results each: radius 1 < 1.5 and depth / radius 18 > 8.
  CAD_REQUIRE(r.size() == 4u);
  for (std::size_t k = 0; k < 4; ++k) {
    CAD_REQUIRE(r[k].entities.size() == 1u);
    CAD_CHECK(!r[k].ok && (r[k].entities[0] == "key.end[+X]" || r[k].entities[0] == "key.end[-X]"));
    CAD_CHECK(r[k].rule == (k % 2 == 0 ? "corner_radius" : "corner_depth_ratio"));
  }
  CAD_CHECK(r[0].entities != r[2].entities && std::fabs(r[0].measured - 1.0) < 1e-12 &&
            std::fabs(r[1].measured - 18.0) < 1e-9);
}
