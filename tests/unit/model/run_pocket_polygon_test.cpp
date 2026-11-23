// run_pocket_polygon_test.cpp — acceptance tests for T-222: run_pocket with `profile polygon(...)`
// (cad/model/run_pocket.hpp; SPEC §4.2.4; docs/algorithms/naming.md: a polygon pocket's faces are
// <op>.floor and <op>.wall[<k>], k the number of the file's edge from point k to point k + 1, the
// closing edge last).
//
// - a triangle in the milled top, its points listed anticlockwise and clockwise: the floor first,
//   then one wall per edge, each wall[k] the plane through the file's points k and k + 1;
// - an L (concave), with a parameter in a coordinate;
// - from the side (-Y): the points are in the setup plane's u, v;
// - errors, each leaving the state unchanged: a polygon that does not read (bad_args, not_pair),
//   a shape no reader takes (unknown_shape), a corner_radius statement next to a polygon (argument,
//   bad_form, at that statement), a polygon that crosses itself or leaves the face (recess);
// - rect, circle and slot pockets are as they were;
// - through build_part and the checks: a wall 0.5 from the stock's side fails the wall thickness.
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

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/check/thickness.hpp"
#include "cad/geom/plane.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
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
    "  param w = 40mm\n"                                      // 3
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

// Is the face called `name` (exactly one must be) a plane through both a and b? A wall is vertical to
// its setup plane, so any point above or below an outline point lies on it.
bool wall_through(const m::PartState& s, const std::string& name, cad::math::Point3 a, cad::math::Point3 b) {
  std::size_t f = s.names.size();
  for (std::size_t k = 0; k < s.names.size(); ++k) {
    if (s.names[k] != name) continue;
    if (f != s.names.size()) return false;
    f = k;
  }
  if (f == s.names.size() || f >= s.body.faces.size()) return false;
  const t::Face& face = s.body.faces[f];
  if (face.surface.kind != t::SurfaceKind::plane) return false;
  const cad::geom::Plane& pl = s.body.planes[face.surface.index];
  return std::fabs(cad::math::dot(a - pl.origin, pl.normal)) < 1e-9 &&
         std::fabs(cad::math::dot(b - pl.origin, pl.normal)) < 1e-9;
}

using Pts = std::vector<cad::math::Point3>;

// Every wall[k], k = 1..n, goes through points k and k + 1 of p (the last through p[n-1] and p[0]),
// and through no other pair's wall: wall[k] does not also contain point k + 2.
bool walls_follow(const m::PartState& s, const Pts& p) {
  const std::size_t n = p.size();
  for (std::size_t k = 0; k < n; ++k) {
    const std::string name = "seat.wall[" + std::to_string(k + 1) + "]";
    if (!wall_through(s, name, p[k], p[(k + 1) % n])) return false;
    if (wall_through(s, name, p[k], p[(k + 2) % n])) return false;
  }
  return true;
}

}  // namespace

CAD_TEST(triangle_from_the_top) {
  const Ran x = run("    setup top\n    profile polygon((20, 10), (60, 10), (w, 40))\n    depth 5\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(x.r.op_error == 0u && x.r.stmt == 0u && x.r.expr == 0u && x.r.arg == m::ArgError::none &&
            x.r.profile == m::ProfileError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_REQUIRE(x.s.names.size() == 10u && x.s.body.faces.size() == 10u);
  for (std::size_t k = 0; k < kMilled.size(); ++k) CAD_CHECK(x.s.names[k] == kMilled[k]);
  // The floor is the first face made, 5 below the milled top; the three walls follow.
  CAD_CHECK(x.s.names[6] == "seat.floor");
  const t::Face& floor = x.s.body.faces[6];
  CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(std::fabs(x.s.body.planes[floor.surface.index].origin.z - 14.0) < 1e-12);
  CAD_CHECK(walls_follow(x.s, Pts{{20, 10, 0}, {60, 10, 0}, {40, 40, 0}}));
  // wall[1] is under the edge y = 10.
  CAD_CHECK(wall_through(x.s, "seat.wall[1]", {0, 10, 3}, {99, 10, 7}));
}

CAD_TEST(triangle_listed_clockwise) {
  // The same triangle with its points the other way round: the same part, and the numbers still
  // follow the file — wall[1] is now under the edge from (20, 10) to (40, 40).
  const Ran x = run("    setup top\n    profile polygon((20, 10), (w, 40), (60, 10))\n    depth 5\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_REQUIRE(x.s.names.size() == 10u && x.s.names[6] == "seat.floor");
  CAD_CHECK(walls_follow(x.s, Pts{{20, 10, 0}, {40, 40, 0}, {60, 10, 0}}));
  CAD_CHECK(wall_through(x.s, "seat.wall[3]", {0, 10, 3}, {99, 10, 7}));
  CAD_CHECK(!wall_through(x.s, "seat.wall[1]", {0, 10, 3}, {99, 10, 7}));
}

CAD_TEST(an_l_shape) {
  // Concave, six walls; started at another corner and listed clockwise too.
  const Pts p = {{10, 10, 0}, {50, 10, 0}, {50, 20, 0}, {20, 20, 0}, {20, 50, 0}, {10, 50, 0}};
  Ran x = run("    setup top\n"
              "    profile polygon((10, 10), (w + 10mm, 10), (50, 20), (20, 20), (20, 50), (10, 50))\n"
              "    depth 2\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(x.s.body).empty());
  CAD_REQUIRE(x.s.names.size() == 13u && x.s.names[6] == "seat.floor");
  CAD_CHECK(walls_follow(x.s, p));
  x = run("    setup top\n"
          "    profile polygon((20, 20), (50, 20), (50, 10), (10, 10), (10, 50), (20, 50))\n"
          "    depth 2\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  CAD_REQUIRE(x.s.names.size() == 13u && x.s.names[6] == "seat.floor");
  CAD_CHECK(walls_follow(x.s, Pts{{20, 20, 0}, {50, 20, 0}, {50, 10, 0}, {10, 10, 0}, {10, 50, 0}, {20, 50, 0}}));
}

CAD_TEST(polygon_from_the_side) {
  // From -Y the profile's u, v are part x, z (D-012): a quadrilateral in the front face, 4 deep.
  for (int pass = 0; pass < 2; ++pass) {
    const Ran x = run(pass == 0 ? "    setup front\n    profile polygon((30, 5), (70, 5), (60, 15), (30, 12))\n    depth 4\n"
                                : "    setup front\n    profile polygon((30, 5), (30, 12), (60, 15), (70, 5))\n    depth 4\n");
    CAD_REQUIRE(x.r.error == m::RunError::none);
    CAD_CHECK(t::check_topology(x.s.body).empty());
    CAD_REQUIRE(x.s.names.size() == 11u && x.s.names[6] == "seat.floor");
    const t::Face& floor = x.s.body.faces[6];
    CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
    CAD_CHECK(std::fabs(x.s.body.planes[floor.surface.index].origin.y - 4.0) < 1e-12);
    CAD_CHECK(walls_follow(x.s, pass == 0 ? Pts{{30, 0, 5}, {70, 0, 5}, {60, 0, 15}, {30, 0, 12}}
                                          : Pts{{30, 0, 5}, {30, 0, 12}, {60, 0, 15}, {70, 0, 5}}));
  }
}

CAD_TEST(profile_errors) {
  // A polygon that does not read: read_polygon's error, statement and node.
  Ran x = run("    setup top\n    profile polygon((20, 10), (60, 10))\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Call);
  x = run("    setup top\n    profile polygon((20, 10), (60, 10), 40)\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_pair && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Number);
  x = run("    setup top\n    profile polygon((20, 10), (60, 10), (40, 30deg))\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_length && x.unchanged);
  x = run("    setup top\n    profile polygon(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  // A shape no reader takes is still unknown, at the call; the others' errors are still their own.
  x = run("    setup top\n    profile ellipse(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::unknown_shape && x.unchanged);
  CAD_CHECK(line_of(x) == 13u && x.r.expr != 0u && x.p.tree.exprs[x.r.expr].kind == l::ExprKind::Call);
  x = run("    setup top\n    profile slot(center: (50, 30), width: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 0))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::not_positive && x.unchanged);
  x = run("    setup top\n    profile circle(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  x = run("    setup top\n    profile rect(center: (50, 30), diameter: 6)\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::bad_args && x.unchanged);
  x = run("    setup top\n    depth 8\n");
  CAD_CHECK(x.r.error == m::RunError::profile && x.r.profile == m::ProfileError::missing && x.unchanged);
  // The setup is still read first, the depth after the profile.
  x = run("    setup nowhere\n    profile polygon((20, 10), (60, 10))\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::setup && x.unchanged);
  x = run("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::missing && x.unchanged);
}

CAD_TEST(corner_radius_with_a_polygon) {
  // A polygon's corners are the points the file lists: a corner_radius is refused, not ignored.
  Ran x = run("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::bad_form && x.unchanged);
  CAD_CHECK(line_of(x) == 15u && x.r.expr == 0u);
  // A corner_radius that does not read is reported as itself.
  x = run("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 0\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::not_positive && x.unchanged);
  CAD_CHECK(line_of(x) == 15u && x.r.expr != 0u);
  // A bad depth comes before the corner_radius.
  x = run("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 0\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::not_positive && line_of(x) == 14u);
}

CAD_TEST(recess_errors) {
  // A polygon that crosses itself: the ring refuses it (RecessOpError::ring), at the op.
  Ran x = run("    setup top\n    profile polygon((20, 10), (60, 40), (60, 10), (20, 40))\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.unchanged);
  CAD_CHECK(x.r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::ring));
  CAD_CHECK(line_of(x) == 11u && x.r.expr == 0u);
  // The polygon leaves the top face: refused, not approximated.
  x = run("    setup top\n    profile polygon((20, 10), (120, 10), (40, 40))\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.unchanged);
  CAD_CHECK(x.r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::placement));
  // Its first point is off the part: no face to cut.
  x = run("    setup top\n    profile polygon((120, 10), (20, 10), (40, 40))\n    depth 5\n");
  CAD_CHECK(x.r.error == m::RunError::recess && x.unchanged);
  CAD_CHECK(x.r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::no_face));
  // Deeper than the part.
  x = run("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 19\n");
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
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n    depth 8\n");
  CAD_REQUIRE(x.r.error == m::RunError::none);
  Names added(x.s.names.begin() + 6, x.s.names.end());
  std::sort(added.begin(), added.end());
  CAD_CHECK((added == Names{"seat.end[+X]", "seat.end[-X]", "seat.floor", "seat.wall[+Y]", "seat.wall[-Y]"}));
  x = run("    setup top\n    profile slot(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n");
  CAD_CHECK(x.r.error == m::RunError::argument && x.r.arg == m::ArgError::bad_form && x.unchanged);
}

CAD_TEST(built_and_checked) {
  // The whole file through build_part, then the thickness check: the wall under the triangle's
  // first edge is 0.5 from the stock's -Y side, and the check says so by its name.
  const std::string src = std::string(kHead) +
                          "  op pocket \"tri\" {\n    setup top\n"
                          "    profile polygon((20, 0.5), (60, 0.5), (40, 30))\n    depth 5\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  const m::BuildResult b = m::build_part(tree, tree.root, kTol);
  CAD_REQUIRE(b.error == m::BuildError::none);
  CAD_REQUIRE(b.state.names.size() == 10u && b.state.names[6] == "tri.floor");
  const std::vector<cad::check::CheckResult> r =
      cad::check::thickness_results(b.state.body, b.state.names, cad::check::RuleSet{});
  std::size_t walls = 0;
  for (const cad::check::CheckResult& c : r) {
    CAD_REQUIRE(c.entities.size() == 1u);
    if (c.rule != "wall_thickness" || c.entities[0].rfind("tri.wall[", 0) != 0) continue;
    ++walls;
    if (c.entities[0] == "tri.wall[1]") {
      CAD_CHECK(!c.ok && std::fabs(c.measured - 0.5) < 1e-9);
    } else {
      CAD_CHECK(c.ok && c.measured > 5.0);
    }
  }
  CAD_CHECK(walls == 3u);
}
