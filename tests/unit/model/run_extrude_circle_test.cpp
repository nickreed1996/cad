// run_extrude_circle_test.cpp — acceptance tests for T-265: `op extrude` takes a `circle` profile
// (cad/model/run_extrude.hpp), through build_part: the body and the roles are extrude_circle's.
//
// - a cylinder on XY, on XZ with an offset and in inches: the three names in face order, the
//   wall's radius and axis, where its ends are, a valid solid;
// - rect, slot and polygon profiles are unchanged; a shape no reader takes is still unknown;
// - errors, each at the statement it names and with nothing built: the circle statement's own (a
//   diameter that is not positive, a missing argument), corner_radius with a circle, and the
//   order: plane, profile, height, corner_radius.
#include "cad/model/run_extrude.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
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

// `op extrude "post" {` is line 3 and `body` starts on line 4; `after` follows the op.
Built build(std::string_view body, std::string_view units = "mm", std::string_view after = "") {
  Built b;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n  op extrude \"post\" {\n" + std::string(body) +
                          "  }\n" + std::string(after) + "}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

const char* const kCircle = "    profile circle(center: (50, 30), diameter: 40)\n";

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

// Built: the three faces side, start, end, a wall of radius r, a valid solid.
bool round_post(const Built& b, double r) {
  if (!b.parsed || b.r.error != m::BuildError::none) return false;
  const cad::topo::Body& body = b.r.state.body;
  if (body.faces.size() != 3u || body.cylinders.size() != 1u || !near(body.cylinders[0].radius, r)) return false;
  if (b.r.state.names != Names({"post.side", "post.start", "post.end"})) return false;
  return cad::topo::check_topology(body).empty() && cad::topo::check_geometry(body).empty();
}

bool failed(const Built& b, m::RunError e, std::string_view keyword, std::uint32_t line) {
  if (!b.parsed || b.r.error != m::BuildError::op || b.r.op != 0u || b.r.run.error != e) return false;
  if (b.r.run.stmt >= b.tree.statements.size()) return false;
  const l::Statement& s = b.tree.statements[b.r.run.stmt];
  return s.keyword == keyword && s.line == line && b.r.state.names.empty() && b.r.state.body.faces.empty();
}

}  // namespace

CAD_TEST(a_cylinder) {
  const Built b = build(std::string(kCircle) + "    height 20\n");
  CAD_REQUIRE(round_post(b, 20.0));
  const cad::topo::Body& body = b.r.state.body;
  const cad::geom::Cylinder& wall = body.cylinders[0];
  CAD_CHECK(near(wall.frame.origin.x, 50.0) && near(wall.frame.origin.y, 30.0) && near(wall.frame.normal.z, 1.0));
  // Face 1 is the start, in the profile plane; face 2 the end, at the height.
  CAD_CHECK(near(body.planes[body.faces[1].surface.index].origin.z, 0.0));
  CAD_CHECK(near(body.planes[body.faces[2].surface.index].origin.z, 20.0));
  // The statements in another order.
  CAD_CHECK(round_post(build(std::string("    height 20\n") + kCircle), 20.0));
}

CAD_TEST(planes_and_units) {
  {  // XZ, 7 along Y: the center's u is X and its v is Z
    const Built b = build(std::string("    plane XZ\n    offset 7\n") + kCircle + "    height 5\n");
    CAD_REQUIRE(round_post(b, 20.0));
    const cad::topo::Body& body = b.r.state.body;
    CAD_CHECK(near(body.cylinders[0].frame.origin.x, 50.0) && near(body.cylinders[0].frame.origin.z, 30.0) &&
              near(body.cylinders[0].frame.normal.y, 1.0));
    CAD_CHECK(near(body.planes[body.faces[1].surface.index].origin.y, 7.0) &&
              near(body.planes[body.faces[2].surface.index].origin.y, 12.0));
  }
  {  // YZ
    const Built b = build(std::string("    plane YZ\n") + kCircle + "    height 5\n");
    CAD_REQUIRE(round_post(b, 20.0));
    CAD_CHECK(near(b.r.state.body.cylinders[0].frame.origin.y, 50.0) && near(b.r.state.body.cylinders[0].frame.origin.z, 30.0));
  }
  {  // a file in inches: a diameter of 0.5 is a radius of 6.35 mm
    const Built b = build("    profile circle(center: (1, 2), diameter: 0.5)\n    height 0.25\n", "in");
    CAD_REQUIRE(round_post(b, 6.35));
    CAD_CHECK(near(b.r.state.body.cylinders[0].frame.origin.x, 25.4) && near(b.r.state.body.cylinders[0].frame.origin.y, 50.8));
    CAD_CHECK(near(b.r.state.body.planes[b.r.state.body.faces[2].surface.index].origin.z, 6.35));
  }
}

CAD_TEST(the_other_profiles) {
  const Built r = build("    profile rect(center: (50, 30), size: (40, 12))\n    height 5\n");
  CAD_REQUIRE(r.parsed && r.r.error == m::BuildError::none);
  CAD_CHECK(r.r.state.names == Names({"post.end", "post.start", "post.side[-Y]", "post.side[+X]", "post.side[+Y]", "post.side[-X]"}));
  const Built s = build("    profile slot(center: (50, 30), size: (40, 12))\n    height 5\n");
  CAD_REQUIRE(s.parsed && s.r.error == m::BuildError::none);
  CAD_CHECK(s.r.state.names == Names({"post.end", "post.start", "post.side[-Y]", "post.round[+X]", "post.side[+Y]", "post.round[-X]"}));
  const Built p = build("    profile polygon((0, 0), (30, 0), (0, 20))\n    height 5\n");
  CAD_REQUIRE(p.parsed && p.r.error == m::BuildError::none);
  CAD_CHECK(p.r.state.names == Names({"post.end", "post.start", "post.side[1]", "post.side[2]", "post.side[3]"}));
  // A shape no reader takes; a malformed slot is still the slot reader's error.
  const Built u = build("    profile ring(center: (50, 30), diameter: 40)\n    height 5\n");
  CAD_CHECK(failed(u, m::RunError::profile, "profile", 4) && u.r.run.profile == m::ProfileError::unknown_shape);
  const Built bad = build("    profile slot(center: (50, 30), size: (40, 0))\n    height 5\n");
  CAD_CHECK(failed(bad, m::RunError::profile, "profile", 4) && bad.r.run.profile != m::ProfileError::unknown_shape);
}

CAD_TEST(errors) {
  using R = m::RunError;
  using A = m::ArgError;
  using P = m::ProfileError;
  // The circle statement's own errors, at the profile statement — the circle reader's, not
  // "unknown shape" from the polygon reader.
  {
    const Built b = build("    profile circle(center: (50, 30), diameter: 0)\n    height 5\n");
    CAD_CHECK(failed(b, R::profile, "profile", 4) && b.r.run.profile == P::not_positive && b.r.run.expr != 0u);
  }
  {
    const Built b = build("    profile circle(center: (50, 30))\n    height 5\n");
    CAD_CHECK(failed(b, R::profile, "profile", 4) && b.r.run.profile != P::none && b.r.run.profile != P::unknown_shape);
  }
  // corner_radius with a circle: refused at the statement; an unreadable one is reported as that.
  {
    const Built b = build(std::string(kCircle) + "    height 5\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::bad_form && b.r.run.expr == 0u);
  }
  {
    const Built b = build(std::string(kCircle) + "    height 5\n    corner_radius 0\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_positive);
  }
  // The order: the plane, then the profile, then the height, then corner_radius.
  {
    const Built b = build("    plane UV\n    profile circle(center: (50, 30), diameter: 0)\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == R::argument &&
              b.tree.statements[b.r.run.stmt].keyword == "plane");
  }
  {
    const Built b = build("    profile circle(center: (50, 30), diameter: 0)\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::profile, "profile", 4));
  }
  {
    const Built b = build(std::string(kCircle) + "    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "op", 3) && b.r.run.arg == A::missing);
  }
  {
    const Built b = build(std::string(kCircle) + "    height 0\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "height", 5) && b.r.run.arg == A::not_positive);
  }
}
