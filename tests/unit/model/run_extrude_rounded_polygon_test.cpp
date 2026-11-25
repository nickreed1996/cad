// run_extrude_rounded_polygon_test.cpp — acceptance tests for T-257: `op extrude` takes
// `corner_radius` on a polygon profile (cad/model/run_extrude.hpp), through build_part: the body
// and the roles are extrude_rounded_polygon's.
//
// - an L with rounded corners on XY and on XZ: the names (sides by the file's edge, corners by the
//   file's point, none for the reflex corner), the corner cylinders, the box, a valid solid;
// - the same points listed the other way round give the same set of names;
// - without corner_radius the polygon is the sharp one, as before; a rect with corner_radius is
//   still the rounded rectangle;
// - errors: a radius too large (the solid's error, at the op), an unreadable radius (at its
//   statement), with nothing built.
#include "cad/model/run_extrude.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"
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

// `op extrude "wing" {` is line 3 and `body` starts on line 4.
Built build(std::string_view body) {
  Built b;
  const std::string src = "part \"p\" {\n  units mm\n  op extrude \"wing\" {\n" + std::string(body) + "  }\n}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

// An L; point 4 — (20, 20) — is the reflex corner.
const char* const kEll = "    profile polygon((0, 0), (60, 0), (60, 20), (20, 20), (20, 50), (0, 50))\n";
const char* const kEllBack = "    profile polygon((0, 50), (20, 50), (20, 20), (60, 20), (60, 0), (0, 0))\n";

bool box_is(const cad::topo::Body& b, double x0, double y0, double z0, double x1, double y1, double z1) {
  if (b.vertices.empty()) return false;
  double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
  for (const cad::topo::Vertex& v : b.vertices) {
    const double p[3] = {v.point.x, v.point.y, v.point.z};
    for (int k = 0; k < 3; ++k) {
      lo[k] = std::min(lo[k], p[k]);
      hi[k] = std::max(hi[k], p[k]);
    }
  }
  const double wl[3] = {x0, y0, z0}, wh[3] = {x1, y1, z1};
  for (int k = 0; k < 3; ++k)
    if (std::fabs(lo[k] - wl[k]) > 1e-9 || std::fabs(hi[k] - wh[k]) > 1e-9) return false;
  return true;
}

// Built: 14 faces (2 ends, 6 sides, 6 corners of radius r — the reflex one too, D-020), a valid solid,
// one name per face.
bool rounded(const Built& b, double r) {
  if (!b.parsed || b.r.error != m::BuildError::none) return false;
  const cad::topo::Body& body = b.r.state.body;
  if (body.faces.size() != 14u || b.r.state.names.size() != 14u || body.cylinders.size() != 6u) return false;
  for (const cad::geom::Cylinder& c : body.cylinders)
    if (std::fabs(c.radius - r) > 1e-9) return false;
  return cad::topo::check_topology(body).empty() && cad::topo::check_geometry(body).empty();
}

bool failed(const Built& b, m::RunError e, std::string_view keyword, std::uint32_t line) {
  if (!b.parsed || b.r.error != m::BuildError::op || b.r.op != 0u || b.r.run.error != e) return false;
  if (b.r.run.stmt >= b.tree.statements.size()) return false;
  const l::Statement& s = b.tree.statements[b.r.run.stmt];
  return s.keyword == keyword && s.line == line && b.r.state.names.empty() && b.r.state.body.faces.empty();
}

Names sorted(Names n) {
  std::sort(n.begin(), n.end());
  return n;
}

}  // namespace

CAD_TEST(a_rounded_ell) {
  const Built b = build(std::string(kEll) + "    height 5\n    corner_radius 4\n");
  CAD_REQUIRE(rounded(b, 4.0));
  CAD_CHECK(b.r.state.names == Names({"wing.end", "wing.start", "wing.corner[1]", "wing.side[1]", "wing.corner[2]",
                                      "wing.side[2]", "wing.corner[3]", "wing.side[3]", "wing.corner[4]", "wing.side[4]", "wing.corner[5]",
                                      "wing.side[5]", "wing.corner[6]", "wing.side[6]"}));
  CAD_CHECK(box_is(b.r.state.body, 0.0, 0.0, 0.0, 60.0, 50.0, 5.0));
  // The same outline with its points the other way round: other numbers, the same solid.
  const Built c = build(std::string(kEllBack) + "    height 5\n    corner_radius 4\n");
  CAD_REQUIRE(rounded(c, 4.0));
  CAD_CHECK(sorted(c.r.state.names) ==
            sorted(Names({"wing.end", "wing.start", "wing.corner[1]", "wing.corner[2]", "wing.corner[3]", "wing.corner[4]", "wing.corner[5]",
                          "wing.corner[6]", "wing.side[1]", "wing.side[2]", "wing.side[3]", "wing.side[4]", "wing.side[5]",
                          "wing.side[6]"})));
  CAD_CHECK(box_is(c.r.state.body, 0.0, 0.0, 0.0, 60.0, 50.0, 5.0));
}

CAD_TEST(on_another_plane) {
  // XZ, 7 along Y: u is X and v is Z. The names are the file's numbers, whatever the plane.
  const Built b = build(std::string("    plane XZ\n    offset 7\n") + kEll + "    height 5\n    corner_radius 4\n");
  CAD_REQUIRE(rounded(b, 4.0));
  CAD_CHECK(box_is(b.r.state.body, 0.0, 7.0, 0.0, 60.0, 12.0, 50.0));
  CAD_CHECK(sorted(b.r.state.names) ==
            sorted(Names({"wing.end", "wing.start", "wing.corner[1]", "wing.corner[2]", "wing.corner[3]", "wing.corner[4]", "wing.corner[5]",
                          "wing.corner[6]", "wing.side[1]", "wing.side[2]", "wing.side[3]", "wing.side[4]", "wing.side[5]",
                          "wing.side[6]"})));
  CAD_CHECK(b.r.state.names[0] == "wing.end" && b.r.state.names[1] == "wing.start");
}

CAD_TEST(the_other_profiles_are_unchanged) {
  {  // no corner_radius: the sharp L
    const Built b = build(std::string(kEll) + "    height 5\n");
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
    CAD_CHECK(b.r.state.names == Names({"wing.end", "wing.start", "wing.side[1]", "wing.side[2]", "wing.side[3]",
                                        "wing.side[4]", "wing.side[5]", "wing.side[6]"}));
    CAD_CHECK(b.r.state.body.cylinders.empty());
  }
  {  // a rect with corner_radius: the rounded rectangle, named by direction
    const Built b = build("    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n    corner_radius 5\n");
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == 10u);
    CAD_CHECK(b.r.state.names[2] == "wing.side[-Y]" && b.r.state.names[3] == "wing.corner[+X-Y]");
  }
}

CAD_TEST(errors) {
  using R = m::RunError;
  using A = m::ArgError;
  const std::string base = std::string(kEll) + "    height 5\n";   // lines 4 and 5; the radius on line 6
  // Too large for the L's side of 20: the solid's own error, at the op.
  for (const char* r : {"10", "25"}) {
    const Built b = build(base + "    corner_radius " + std::string(r) + "\n");
    CAD_CHECK(failed(b, R::op, "op", 3) && b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::ring));
  }
  CAD_CHECK(rounded(build(base + "    corner_radius 9.5\n"), 9.5));
  // An unreadable radius: its own error at its statement.
  {
    const Built b = build(base + "    corner_radius 0\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_positive && b.r.run.expr != 0u);
  }
  {
    const Built b = build(base + "    corner_radius\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::bad_form);
  }
  // A polygon that cannot be read is still the profile's error, before the radius is looked at.
  {
    const Built b = build("    profile polygon((0, 0), (10, 0))\n    height 5\n    corner_radius 0\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.state.names.empty());
    CAD_CHECK(b.r.run.error == R::profile);
  }
  // The height is judged before the radius.
  {
    const Built b = build(std::string(kEll) + "    corner_radius 4\n");
    CAD_CHECK(failed(b, R::argument, "op", 3) && b.r.run.arg == A::missing);
  }
}
