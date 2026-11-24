// run_extrude_rounded_test.cpp — acceptance tests for T-255: `op extrude` takes `corner_radius` on
// a rect profile (cad/model/run_extrude.hpp), through build_part: the body is the rounded rectangle
// of extrude_rounded_rect and its faces are named by extrude_ring_roles.
//
// - a rounded plate on XY, on XZ with an offset, in inches and with a parameter: the names, the
//   corner cylinders' radius, the box it occupies, a valid solid;
// - without corner_radius nothing changes; later ops cut the rounded plate;
// - errors, each at the statement it names and with nothing built: a radius that cannot be read,
//   a radius too large for the rectangle (the solid's error, at the op), corner_radius on a
//   polygon profile (not supported yet); the height is still judged before the radius.
#include "cad/model/run_extrude.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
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

// `part "p" {` is line 1, the units line 2, `op extrude "body" {` line 3 and `body` starts on line 4;
// `after` follows the op.
Built build(std::string_view body, std::string_view units = "mm", std::string_view after = "") {
  Built b;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n  op extrude \"body\" {\n" + std::string(body) +
                          "  }\n" + std::string(after) + "}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

const char* const kRect = "    profile rect(center: (50, 30), size: (100, 60))\n";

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

// Built: 10 faces, 4 corner cylinders of radius r, a valid solid, one name per face.
bool rounded(const Built& b, double r) {
  if (!b.parsed || b.r.error != m::BuildError::none) return false;
  const cad::topo::Body& body = b.r.state.body;
  if (body.faces.size() != 10u || b.r.state.names.size() != 10u || body.cylinders.size() != 4u) return false;
  for (const cad::geom::Cylinder& c : body.cylinders)
    if (std::fabs(c.radius - r) > 1e-9) return false;
  return cad::topo::check_topology(body).empty() && cad::topo::check_geometry(body).empty();
}

// The build failed in the extrude op with run error `e`, at the statement `keyword` on `line`, and
// nothing was built.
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

CAD_TEST(a_rounded_plate) {
  const Built b = build(std::string(kRect) + "    height 20\n    corner_radius 5\n");
  CAD_REQUIRE(rounded(b, 5.0));
  CAD_CHECK(b.r.state.names == Names({"body.end", "body.start", "body.side[-Y]", "body.corner[+X-Y]", "body.side[+X]",
                                      "body.corner[+X+Y]", "body.side[+Y]", "body.corner[-X+Y]", "body.side[-X]",
                                      "body.corner[-X-Y]"}));
  CAD_CHECK(box_is(b.r.state.body, 0.0, 0.0, 0.0, 100.0, 60.0, 20.0));
  // The statements may come in any order.
  const Built c = build(std::string("    corner_radius 5\n    height 20\n") + kRect);
  CAD_REQUIRE(rounded(c, 5.0));
  CAD_CHECK(c.r.state.names == b.r.state.names);
}

CAD_TEST(planes_units_and_parameters) {
  {  // XZ, 5 along Y: u is X, v is Z
    const Built b = build(std::string("    plane XZ\n    offset 5\n") + kRect + "    height 7\n    corner_radius 4\n");
    CAD_REQUIRE(rounded(b, 4.0));
    CAD_CHECK(box_is(b.r.state.body, 0.0, 5.0, 0.0, 100.0, 12.0, 60.0));
    CAD_CHECK(b.r.state.names[0] == "body.end" && b.r.state.names[1] == "body.start");
    CAD_CHECK(sorted(b.r.state.names) ==
              sorted(Names({"body.end", "body.start", "body.side[-X]", "body.side[+X]", "body.side[-Z]", "body.side[+Z]",
                            "body.corner[-X-Z]", "body.corner[+X-Z]", "body.corner[-X+Z]", "body.corner[+X+Z]"})));
  }
  {  // YZ
    const Built b = build(std::string("    plane YZ\n") + kRect + "    height 7\n    corner_radius 4\n");
    CAD_REQUIRE(rounded(b, 4.0));
    CAD_CHECK(box_is(b.r.state.body, 0.0, 0.0, 0.0, 7.0, 100.0, 60.0));
    CAD_CHECK(b.r.state.names[3] == "body.corner[+Y-Z]");
  }
  {  // a file in inches: a plain radius is inches; a length with a unit is what it says
    const Built b = build("    profile rect(center: (2, 1), size: (4, 2))\n    height 1\n    corner_radius 0.25\n", "in");
    CAD_REQUIRE(rounded(b, 6.35));
    CAD_CHECK(box_is(b.r.state.body, 0.0, 0.0, 0.0, 101.6, 50.8, 25.4));
    const Built c = build("    profile rect(center: (2, 1), size: (4, 2))\n    height 1\n    corner_radius 3mm\n", "in");
    CAD_CHECK(rounded(c, 3.0));
  }
  {  // a parameter and arithmetic in the value
    Built b;
    std::vector<l::Diagnostic> d;
    const std::string src = std::string("part \"p\" {\n  units mm\n  param r = 2mm\n  op extrude \"body\" {\n") + kRect +
                            "    height 20\n    corner_radius r * 3\n  }\n}\n";
    b.parsed = l::parse_file(l::tokenize(src), b.tree, d);
    CAD_REQUIRE(b.parsed);
    b.r = m::build_part(b.tree, b.tree.root, 1e-6);
    CAD_CHECK(rounded(b, 6.0));
  }
}

CAD_TEST(without_a_radius_and_with_later_ops) {
  {  // no corner_radius: the sharp box, as before
    const Built b = build(std::string(kRect) + "    height 20\n");
    CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::none);
    CAD_CHECK(b.r.state.names ==
              Names({"body.end", "body.start", "body.side[-Y]", "body.side[+X]", "body.side[+Y]", "body.side[-X]"}));
    CAD_CHECK(b.r.state.body.cylinders.empty());
  }
  {  // a rounded pocket and a hole cut into the rounded plate
    const Built b = build(std::string(kRect) + "    height 20\n    corner_radius 5\n", "mm",
                          "  setup top { access +Z }\n"
                          "  op pocket \"slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
                          "    depth 8\n    corner_radius 3\n  }\n"
                          "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                          "    pattern grid(origin: (15, 15), pitch: (1, 1), count: (1, 1))\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_REQUIRE(b.r.error == m::BuildError::none);
    // 10 of the plate, 9 of the pocket, 2 of the hole.
    CAD_CHECK(b.r.state.names.size() == 21u && b.r.state.names[3] == "body.corner[+X-Y]");
    CAD_CHECK(cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty());
  }
}

CAD_TEST(errors) {
  using R = m::RunError;
  using A = m::ArgError;
  const std::string base = std::string(kRect) + "    height 20\n";   // lines 4 and 5; the radius on line 6
  // The radius cannot be read: its own error, at its statement, with the expression when it has one.
  {
    const Built b = build(base + "    corner_radius 0\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_positive && b.r.run.expr != 0u);
  }
  {
    const Built b = build(base + "    corner_radius -2\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_positive);
  }
  {
    const Built b = build(base + "    corner_radius 30deg\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_length);
  }
  {
    const Built b = build(base + "    corner_radius nosuch\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::eval);
  }
  {
    const Built b = build(base + "    corner_radius\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::bad_form);
  }
  {
    const Built b = build(base + "    corner_radius 2\n    corner_radius 3\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == R::argument && b.r.run.arg == A::duplicate);
    CAD_CHECK(b.r.state.names.empty());
  }
  // Too large for the rectangle (60 across leaves nothing straight at radius 30): the solid's own
  // error, reported at the op.
  for (const char* r : {"30", "40", "1000"}) {
    const Built b = build(base + "    corner_radius " + std::string(r) + "\n");
    CAD_CHECK(failed(b, R::op, "op", 3) && b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::ring));
  }
  CAD_CHECK(rounded(build(base + "    corner_radius 29\n"), 29.0));
  // A polygon profile does not take corner_radius yet: refused at the statement, whatever it says.
  {
    const Built b = build("    profile polygon((0, 0), (30, 0), (30, 20), (0, 20))\n    height 20\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::bad_form && b.r.run.expr == 0u);
  }
  // The earlier statements are still judged first: no height, a bad plane.
  {
    const Built b = build(std::string(kRect) + "    corner_radius 0\n");
    CAD_CHECK(failed(b, R::argument, "op", 3) && b.r.run.arg == A::missing);
  }
  {
    const Built b = build(std::string("    plane UV\n") + kRect + "    height 20\n    corner_radius 0\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == R::argument &&
              b.tree.statements[b.r.run.stmt].keyword == "plane");
  }
  // A polygon's unreadable radius is the radius's error, before "not supported".
  {
    const Built b = build("    profile polygon((0, 0), (30, 0), (30, 20), (0, 20))\n    height 20\n    corner_radius 0\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_positive);
  }
}
