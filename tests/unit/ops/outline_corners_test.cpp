// outline_corners_test.cpp — acceptance tests for T-280: on an outline `corner_radius` rounds EVERY
// corner of a polygon (D-020): extrude_rounded_polygon (cad/ops/extrude_rounded_polygon.hpp) builds
// on filleted_polygon_ring.
//
// - an L: 6 sides and 6 corners, the reflex corner's face a reversed cylinder named corner[4] like
//   the others; the volume is the L's less four slivers net (five taken off, one filled in);
// - a notch with two reflex corners, listed either way round, on another plane;
// - a convex polygon is exactly as before; a radius that fits the convex corners but uses up the
//   side between two reflex ones is too_round now;
// - through the build: `op extrude` and `op contour` with a polygon and corner_radius; `cad check`
//   passes the contour's inside corner on corner_radius, which it failed while the corner was sharp.
#include "cad/ops/extrude_rounded_polygon.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/check_cmd.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/model/build.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;
using Points = std::vector<std::array<double, 2>>;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;

// An L: point 4 — (20, 20) — is the reflex corner. Area 1800.
const Points kEll = {{0, 0}, {60, 0}, {60, 20}, {20, 20}, {20, 50}, {0, 50}};
// A notch cut into the top of a 40 x 30 block: points 5 and 6 are reflex. Area 1200 - 200.
const Points kNotch = {{0, 0}, {40, 0}, {40, 30}, {30, 30}, {30, 10}, {20, 10}, {20, 30}, {0, 30}};

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

std::size_t count(const Names& names, std::string_view prefix) {
  std::size_t n = 0;
  for (const std::string& s : names) n += s.rfind(prefix, 0) == 0 ? 1u : 0u;
  return n;
}

// The faces that are reversed are exactly the ones with these roles.
bool reversed_are(const o::ExtrudeRoundedPolygonResult& r, const Names& roles) {
  for (std::size_t f = 0; f < r.body.faces.size(); ++f) {
    bool want = false;
    for (const std::string& x : roles) want = want || r.roles[f] == x;
    if (r.body.faces[f].reversed != want) return false;
  }
  return true;
}

double sliver(double r) { return r * r * (1.0 - kPi / 4.0); }

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool ok = false;
};
Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d)) return b;
  b.r = m::build_part(b.tree, b.tree.root, kTol);
  b.ok = b.r.error == m::BuildError::none;
  return b;
}

}  // namespace

CAD_TEST(an_l) {
  const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, 4.0, 2, 0.0, 5.0, kTol);
  CAD_REQUIRE(r.error == o::ExtrudeError::none);
  CAD_CHECK(r.roles == Names({"end", "start", "corner[1]", "side[1]", "corner[2]", "side[2]", "corner[3]", "side[3]",
                              "corner[4]", "side[4]", "corner[5]", "side[5]", "corner[6]", "side[6]"}));
  CAD_CHECK(r.body.faces.size() == 14u && r.body.cylinders.size() == 6u && valid(r.body));
  CAD_CHECK(reversed_are(r, {"corner[4]"}));
  const double exact = (1800.0 - 5.0 * sliver(4.0) + sliver(4.0)) * 5.0;
  const double v = volume(r.body);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  // More than the convex-only rounding would leave: the reflex corner's sliver is filled in.
  CAD_CHECK(v > (1800.0 - 5.0 * sliver(4.0)) * 5.0 + 0.5 * sliver(4.0) * 5.0);
}

CAD_TEST(a_notch_either_way_round_on_another_plane) {
  for (const std::uint8_t axis : {std::uint8_t{2}, std::uint8_t{0}, std::uint8_t{1}}) {
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kNotch, 2.0, axis, 3.0, 4.0, kTol);
    CAD_REQUIRE(r.error == o::ExtrudeError::none);
    CAD_CHECK(r.body.faces.size() == 18u && r.body.cylinders.size() == 8u && valid(r.body));
    CAD_CHECK(count(r.roles, "corner[") == 8u && count(r.roles, "side[") == 8u);
    CAD_CHECK(reversed_are(r, {"corner[5]", "corner[6]"}));
    const double exact = (1000.0 - 6.0 * sliver(2.0) + 2.0 * sliver(2.0)) * 4.0;
    const double v = volume(r.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
    // The same outline listed the other way round: the reflex corners are its points 3 and 4.
    const Points back(kNotch.rbegin(), kNotch.rend());
    const o::ExtrudeRoundedPolygonResult q = o::extrude_rounded_polygon(back, 2.0, axis, 3.0, 4.0, kTol);
    CAD_REQUIRE(q.error == o::ExtrudeError::none);
    CAD_CHECK(q.body.faces.size() == 18u && valid(q.body) && reversed_are(q, {"corner[3]", "corner[4]"}));
    CAD_CHECK(std::fabs(volume(q.body) - v) < 1e-6 * exact);
  }
}

CAD_TEST(convex_polygons_and_the_radius_limit) {
  // A triangle has no reflex corner: as before, nothing reversed.
  const Points tri = {{0, 0}, {40, 0}, {0, 30}};
  const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(tri, 2.0, 2, 0.0, 10.0, kTol);
  CAD_REQUIRE(r.error == o::ExtrudeError::none);
  CAD_CHECK(r.roles == Names({"end", "start", "corner[1]", "side[1]", "corner[2]", "side[2]", "corner[3]", "side[3]"}));
  CAD_CHECK(reversed_are(r, {}) && valid(r.body));
  // The notch's floor, between its two reflex corners, is 10 long: r = 4.9 fits, r = 5 does not —
  // although every side that ends in a convex corner would still have room.
  const Points wide = {{0, 0}, {70, 0}, {70, 40}, {40, 40}, {40, 10}, {30, 10}, {30, 40}, {0, 40}};
  CAD_CHECK(o::extrude_rounded_polygon(wide, 4.9, 2, 0.0, 5.0, kTol).error == o::ExtrudeError::none);
  const o::ExtrudeRoundedPolygonResult big = o::extrude_rounded_polygon(wide, 5.0, 2, 0.0, 5.0, kTol);
  CAD_CHECK(big.error == o::ExtrudeError::ring && big.ring == cad::geom::RingError::too_round && big.body.faces.empty() &&
            big.roles.empty());
}

CAD_TEST(through_the_build_and_the_checks) {
  {  // op extrude: the L's inside corner is a face like the others
    const Built b = build("part \"p\" {\n  units mm\n  op extrude \"wing\" {\n"
                          "    profile polygon((0, 0), (60, 0), (60, 20), (20, 20), (20, 50), (0, 50))\n"
                          "    height 5\n    corner_radius 4\n  }\n}\n");
    CAD_REQUIRE(b.ok);
    CAD_CHECK(b.r.state.names.size() == 14u && count(b.r.state.names, "wing.corner[") == 6u);
    CAD_CHECK(b.r.state.names[8] == "wing.corner[4]" && b.r.state.body.faces[8].reversed);
  }
  // op contour on a stock, then `cad check`: the inside corner has the radius the file gives it.
  const std::string part =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
      "  op contour \"outline\" {\n    setup top\n"
      "    profile polygon((5, 5), (95, 5), (95, 30), (60, 30), (60, 55), (5, 55))\n    corner_radius 3\n  }\n}\n";
  {
    const Built b = build(part);
    CAD_REQUIRE(b.ok);
    CAD_CHECK(count(b.r.state.names, "outline.corner[") == 6u && count(b.r.state.names, "outline.wall[") == 6u);
  }
  cad::cli::CheckOptions opt;
  opt.file = "p.part";
  opt.all = true;
  const cad::cli::CheckRun c = cad::cli::run_check(part, opt, nullptr);
  CAD_CHECK(c.err.empty());
  CAD_CHECK(c.out.find("ok   outline.corner[4]: corner_radius 3 >= 1.5 (min_tool_diameter)\n") != std::string::npos);
  // No sharp inside corner is left to report, and the outside corners are not judged as inside ones.
  CAD_CHECK(c.out.find("outline.wall[3] & outline.wall[4]") == std::string::npos);
  CAD_CHECK(c.out.find("outline.corner[1]: corner_radius") == std::string::npos);
}
