// run_extrude_slot_test.cpp — acceptance tests for T-263: `op extrude` takes a `slot` profile
// (cad/model/run_extrude.hpp), through build_part: the body and the roles are extrude_slot's.
//
// - a slot on XY (long in u, long in v), on XZ with an offset and in inches: the names, the two
//   half cylinders, where the solid is, a valid solid;
// - a later op cuts it; rect and polygon profiles are unchanged; a shape no reader takes is still
//   unknown;
// - errors, each at the statement it names and with nothing built: the slot statement's own
//   (a size that is not positive, a missing argument), a square (the solid's error, at the op),
//   corner_radius with a slot (its ends are round already), and the order: plane, profile,
//   height, corner_radius.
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
#include "cad/model/profile.hpp"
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

// `op extrude "link" {` is line 3 and `body` starts on line 4; `after` follows the op.
Built build(std::string_view body, std::string_view units = "mm", std::string_view after = "") {
  Built b;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n  op extrude \"link\" {\n" + std::string(body) +
                          "  }\n" + std::string(after) + "}\n";
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

const char* const kSlot = "    profile slot(center: (50, 30), size: (40, 12))\n";

// The vertices span exactly lo .. hi (they are where the flat sides meet the round ends).
bool spans(const cad::topo::Body& b, double x0, double y0, double z0, double x1, double y1, double z1) {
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

// Built: 6 faces, 2 half cylinders of radius r, a valid solid, one name per face.
bool slotted(const Built& b, double r) {
  if (!b.parsed || b.r.error != m::BuildError::none) return false;
  const cad::topo::Body& body = b.r.state.body;
  if (body.faces.size() != 6u || b.r.state.names.size() != 6u || body.cylinders.size() != 2u) return false;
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

}  // namespace

CAD_TEST(a_slot) {
  {  // long in u = X
    const Built b = build(std::string(kSlot) + "    height 5\n");
    CAD_REQUIRE(slotted(b, 6.0));
    CAD_CHECK(b.r.state.names ==
              Names({"link.end", "link.start", "link.side[-Y]", "link.round[+X]", "link.side[+Y]", "link.round[-X]"}));
    CAD_CHECK(spans(b.r.state.body, 36.0, 24.0, 0.0, 64.0, 36.0, 5.0));
  }
  {  // long in v = Y; the statements in another order
    const Built b = build("    height 5\n    profile slot(center: (50, 30), size: (12, 40))\n");
    CAD_REQUIRE(slotted(b, 6.0));
    CAD_CHECK(b.r.state.names ==
              Names({"link.end", "link.start", "link.side[+X]", "link.round[+Y]", "link.side[-X]", "link.round[-Y]"}));
    CAD_CHECK(spans(b.r.state.body, 44.0, 16.0, 0.0, 56.0, 44.0, 5.0));
  }
}

CAD_TEST(planes_and_units) {
  {  // XZ, 7 along Y: u is X and v is Z
    const Built b = build(std::string("    plane XZ\n    offset 7\n") + kSlot + "    height 5\n");
    CAD_REQUIRE(slotted(b, 6.0));
    CAD_CHECK(b.r.state.names ==
              Names({"link.end", "link.start", "link.side[+Z]", "link.round[+X]", "link.side[-Z]", "link.round[-X]"}));
    CAD_CHECK(spans(b.r.state.body, 36.0, 7.0, 24.0, 64.0, 12.0, 36.0));
  }
  {  // YZ
    const Built b = build(std::string("    plane YZ\n") + kSlot + "    height 5\n");
    CAD_REQUIRE(slotted(b, 6.0));
    CAD_CHECK(b.r.state.names[3] == "link.round[+Y]" && spans(b.r.state.body, 0.0, 36.0, 24.0, 5.0, 64.0, 36.0));
  }
  {  // a file in inches: 2 x 0.5 in is 50.8 x 12.7 mm, so the ends have radius 6.35
    const Built b = build("    profile slot(center: (2, 1), size: (2, 0.5))\n    height 0.25\n", "in");
    CAD_REQUIRE(slotted(b, 6.35));
    CAD_CHECK(spans(b.r.state.body, 25.4 + 6.35, 25.4 - 6.35, 0.0, 76.2 - 6.35, 25.4 + 6.35, 6.35));
  }
}

CAD_TEST(with_later_ops_and_other_profiles) {
  {  // a hole through one end of the link
    const Built b = build(std::string(kSlot) + "    height 5\n", "mm",
                          "  setup top { access +Z }\n"
                          "  op hole \"pin\" {\n    setup top\n    type drilled\n    diameter 4\n    depth 3\n"
                          "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_REQUIRE(b.r.error == m::BuildError::none);
    CAD_CHECK(b.r.state.names.size() == 8u && b.r.state.names[6] == "pin.bore");
    CAD_CHECK(cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty());
  }
  {  // a rect and a polygon are what they were
    const Built r = build("    profile rect(center: (50, 30), size: (40, 12))\n    height 5\n");
    CAD_REQUIRE(r.parsed && r.r.error == m::BuildError::none);
    CAD_CHECK(r.r.state.names ==
              Names({"link.end", "link.start", "link.side[-Y]", "link.side[+X]", "link.side[+Y]", "link.side[-X]"}));
    const Built p = build("    profile polygon((0, 0), (30, 0), (0, 20))\n    height 5\n");
    CAD_REQUIRE(p.parsed && p.r.error == m::BuildError::none);
    CAD_CHECK(p.r.state.names == Names({"link.end", "link.start", "link.side[1]", "link.side[2]", "link.side[3]"}));
  }
  {  // a shape no reader takes
    const Built b = build("    profile oval(center: (50, 30), size: (40, 12))\n    height 5\n");
    CAD_CHECK(failed(b, m::RunError::profile, "profile", 4) && b.r.run.profile == m::ProfileError::unknown_shape);
  }
}

CAD_TEST(errors) {
  using R = m::RunError;
  using A = m::ArgError;
  using P = m::ProfileError;
  // The slot statement's own errors, at the profile statement: they are the slot reader's, not
  // "unknown shape" from the polygon reader.
  {
    const Built b = build("    profile slot(center: (50, 30), size: (40, 0))\n    height 5\n");
    CAD_CHECK(failed(b, R::profile, "profile", 4) && b.r.run.profile != P::none && b.r.run.profile != P::unknown_shape);
    CAD_CHECK(b.r.run.expr != 0u);
  }
  {
    const Built b = build("    profile slot(center: (50, 30))\n    height 5\n");
    CAD_CHECK(failed(b, R::profile, "profile", 4) && b.r.run.profile != P::none && b.r.run.profile != P::unknown_shape);
  }
  // A square is no slot: the solid's own error, at the op.
  {
    const Built b = build("    profile slot(center: (50, 30), size: (12, 12))\n    height 5\n");
    CAD_CHECK(failed(b, R::op, "op", 3) && b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::ring));
  }
  // corner_radius with a slot: refused at the statement, whatever radius it gives; an unreadable
  // one is reported as that.
  {
    const Built b = build(std::string(kSlot) + "    height 5\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::bad_form && b.r.run.expr == 0u);
  }
  {
    const Built b = build(std::string(kSlot) + "    height 5\n    corner_radius 0\n");
    CAD_CHECK(failed(b, R::argument, "corner_radius", 6) && b.r.run.arg == A::not_positive);
  }
  // The order: the plane, then the profile, then the height, then corner_radius.
  {
    const Built b = build("    plane UV\n    profile slot(center: (50, 30), size: (40, 0))\n");
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.run.error == R::argument &&
              b.tree.statements[b.r.run.stmt].keyword == "plane");
  }
  {
    const Built b = build("    profile slot(center: (50, 30), size: (40, 0))\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::profile, "profile", 4));
  }
  {
    const Built b = build(std::string(kSlot) + "    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "op", 3) && b.r.run.arg == A::missing);
  }
  {
    const Built b = build(std::string(kSlot) + "    height 0\n    corner_radius 2\n");
    CAD_CHECK(failed(b, R::argument, "height", 5) && b.r.run.arg == A::not_positive);
  }
}
