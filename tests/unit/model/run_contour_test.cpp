// run_contour_test.cpp — acceptance tests for T-275: run_contour (cad/model/run_contour.hpp), the
// runner of `op contour` (D-019): a through cut around a block, built as the profile's solid.
//
// - a rect around the stock from the top: the solid, the two faces across the cut keep their names,
//   the four walls are named by where they are; the same from below; after a face mill the milled
//   face's name is kept and the height is the milled one;
// - from a side setup the profile is read in that plane and the cut runs along that axis;
// - every profile kind: rounded rect, polygon, rounded polygon, slot, circle, with their roles;
// - errors, each with the state unchanged: a patterned name, the setup, the profile, corner_radius,
//   a body that is no block, a shape that cannot be built, a profile reaching the block's side —
//   also by an arc — in that order.
#include "cad/model/run_contour.hpp"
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
#include "cad/math/vec3.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace ops = cad::ops;
namespace t = cad::topo;
using Names = std::vector<std::string>;
using C = m::ContourError;

namespace {

const double kTol = 1e-6;

struct Run {
  l::SyntaxTree tree;
  m::PartState state;
  m::RunResult r;
  bool ok = false;        // parsed and the ops before the contour ran
  Names before;           // the names before the contour op
  std::size_t faces_before = 0;
};

// The stock 100 x 60 x 20, then every op of the file in order; the LAST op is the contour under test
// (a face_mill before it is run with run_face_mill). `ops_text` holds whole op statements. A
// `hole` flag cuts a round pocket into the top first, so the body is no block.
Run run(std::string_view ops_text, bool hole = false) {
  Run x;
  const std::string src = "part \"p\" {\n  units mm\n  param w = 90\n  process mill_3axis { stock block(100, 60, 20) }\n"
                          "  setup top { access +Z }\n  setup under { access -Z }\n  setup right { access +X }\n"
                          "  setup back { access +Y }\n" + std::string(ops_text) + "}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), x.tree, d) || x.tree.statements.empty()) return x;
  const m::ParamsResult params = m::collect_params(x.tree, x.tree.root);
  const m::FileUnits units = m::file_units(x.tree, x.tree.root);
  const m::SetupsResult setups = m::collect_setups(x.tree, x.tree.root);
  const m::OpsResult ol = m::collect_ops(x.tree, x.tree.root);
  if (params.error != m::ParamError::none || units.error != m::UnitsError::none ||
      setups.error != m::SetupsError::none || ol.error != m::OpsError::none || ol.ops.empty())
    return x;
  m::OpContext ctx;
  ctx.tree = &x.tree;
  ctx.params = std::span<const m::Param>(params.params.data(), params.params.size());
  ctx.file_factor = units.factor;
  ctx.setups = std::span<const m::SetupRecord>(setups.setups.data(), setups.setups.size());
  ctx.tol = kTol;
  x.state = m::stock_state(ops::make_stock({100.0, 60.0, 20.0}, kTol).body);
  for (std::size_t k = 0; k + 1 < ol.ops.size(); ++k) {
    if (m::run_face_mill(x.state, ctx, ol.ops[k]).error != m::RunError::none) return x;
  }
  if (hole) {
    ops::RecessOpResult h = ops::round_hole(x.state.body, cad::math::Vec3{0, 0, 1}, {50, 30}, 6.0, 5.0, kTol);
    if (h.error != ops::RecessOpError::none) return x;
    x.state.body = std::move(h.body);
    while (x.state.names.size() < x.state.body.faces.size()) x.state.names.push_back("h.face");
  }
  x.before = x.state.names;
  x.faces_before = x.state.body.faces.size();
  x.r = m::run_contour(x.state, ctx, ol.ops.back());
  x.ok = true;
  return x;
}

std::string contour(std::string_view body, std::string_view name = "outline") {
  return "  op contour \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) < eps; }

bool built(const Run& x) {
  return x.ok && x.r.error == m::RunError::none && x.state.names.size() == x.state.body.faces.size() &&
         t::check_topology(x.state.body).empty() && t::check_geometry(x.state.body).empty();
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

// A failure of the op itself with this ContourError, at the op statement, the state untouched.
bool refused(const Run& x, C e) {
  if (!x.ok || x.r.error != m::RunError::op || x.r.op_error != static_cast<std::uint8_t>(e)) return false;
  if (x.r.stmt >= x.tree.statements.size() || x.tree.statements[x.r.stmt].keyword != "op") return false;
  return x.state.names == x.before && x.state.body.faces.size() == x.faces_before;
}

bool failed(const Run& x, m::RunError e, std::string_view keyword) {
  if (!x.ok || x.r.error != e || x.r.stmt >= x.tree.statements.size()) return false;
  return x.tree.statements[x.r.stmt].keyword == keyword && x.state.names == x.before &&
         x.state.body.faces.size() == x.faces_before;
}

const char* const kRect = "    setup top\n    profile rect(center: (50, 30), size: (w, 50))\n";

}  // namespace

CAD_TEST(a_rect_around_the_stock) {
  {
    const Run x = run(contour(kRect));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names == Names({"stock.top", "stock.bottom", "outline.wall[-Y]", "outline.wall[+X]",
                                      "outline.wall[+Y]", "outline.wall[-X]"}));
    CAD_CHECK(spans(x.state.body, 0, 5, 95) && spans(x.state.body, 1, 5, 55) && spans(x.state.body, 2, 0, 20));
    const std::optional<double> v = t::polyhedron_volume(x.state.body);
    CAD_CHECK(v.has_value() && near(*v, 90.0 * 50.0 * 20.0, 1e-6));
  }
  {  // from below: the same solid, and each face keeps its own name (end is still the +Z face)
    const Run x = run(contour("    setup under\n    profile rect(center: (50, 30), size: (w, 50))\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names == Names({"stock.top", "stock.bottom", "outline.wall[-Y]", "outline.wall[+X]",
                                      "outline.wall[+Y]", "outline.wall[-X]"}));
    CAD_CHECK(spans(x.state.body, 2, 0, 20));
  }
  {  // after a face mill: the milled face's name stays, and the cut is 19 high
    const Run x = run("  op face_mill \"top_face\" { setup top; depth 1 }\n" + contour(kRect, "rim"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names == Names({"top_face.floor", "stock.bottom", "rim.wall[-Y]", "rim.wall[+X]",
                                      "rim.wall[+Y]", "rim.wall[-X]"}));
    CAD_CHECK(spans(x.state.body, 2, 0, 19) && spans(x.state.body, 0, 5, 95));
  }
  {  // a face mill from below moves the start level
    const Run x = run("  op face_mill \"under_face\" { setup under; depth 2 }\n" + contour(kRect));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names[0] == "stock.top" && x.state.names[1] == "under_face.floor");
    CAD_CHECK(spans(x.state.body, 2, 2, 20));
  }
}

CAD_TEST(from_a_side) {
  {  // +X: the profile is (y, z); the cut runs the stock's whole X
    const Run x = run(contour("    setup right\n    profile rect(center: (30, 10), size: (50, 16))\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(spans(x.state.body, 0, 0, 100) && spans(x.state.body, 1, 5, 55) && spans(x.state.body, 2, 2, 18));
    CAD_CHECK(x.state.names[0] == "stock.side[+X]" && x.state.names[1] == "stock.side[-X]");
    CAD_CHECK(x.state.names.size() == 6u);
    std::size_t walls = 0;
    for (const std::string& n : x.state.names) walls += n.rfind("outline.wall[", 0) == 0 ? 1u : 0u;
    CAD_CHECK(walls == 4u);
  }
  {  // +Y: the profile is (x, z)
    const Run x = run(contour("    setup back\n    profile rect(center: (50, 10), size: (80, 16))\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(spans(x.state.body, 0, 10, 90) && spans(x.state.body, 1, 0, 60) && spans(x.state.body, 2, 2, 18));
    CAD_CHECK(x.state.names[0] == "stock.side[+Y]" && x.state.names[1] == "stock.side[-Y]");
  }
}

CAD_TEST(every_profile_kind) {
  {
    const Run x = run(contour(std::string(kRect) + "    corner_radius 5\n"));
    CAD_REQUIRE(built(x));
    CAD_REQUIRE(x.state.names.size() == 10u);
    CAD_CHECK(x.state.names[0] == "stock.top" && x.state.names[1] == "stock.bottom");
    std::size_t walls = 0, corners = 0;
    for (const std::string& n : x.state.names) {
      walls += n.rfind("outline.wall[", 0) == 0 ? 1u : 0u;
      corners += n.rfind("outline.corner[", 0) == 0 ? 1u : 0u;
    }
    CAD_CHECK(walls == 4u && corners == 4u && x.state.body.cylinders.size() == 4u);
  }
  {
    const Run x = run(contour("    setup top\n    profile polygon((10, 10), (90, 10), (50, 50))\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names == Names({"stock.top", "stock.bottom", "outline.wall[1]", "outline.wall[2]", "outline.wall[3]"}));
  }
  {
    const Run x = run(contour("    setup top\n    profile polygon((10, 10), (90, 10), (50, 50))\n    corner_radius 4\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names.size() == 8u && x.state.body.cylinders.size() == 3u);
    std::size_t corners = 0;
    for (const std::string& n : x.state.names) corners += n.rfind("outline.corner[", 0) == 0 ? 1u : 0u;
    CAD_CHECK(corners == 3u);
  }
  {
    const Run x = run(contour("    setup top\n    profile slot(center: (50, 30), size: (80, 30))\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names == Names({"stock.top", "stock.bottom", "outline.wall[-Y]", "outline.end[+X]",
                                      "outline.wall[+Y]", "outline.end[-X]"}));
  }
  {  // a circle: the cylinder's face order is wall, start, end
    const Run x = run(contour("    setup top\n    profile circle(center: (50, 30), diameter: 50)\n"));
    CAD_REQUIRE(built(x));
    CAD_CHECK(x.state.names == Names({"outline.wall", "stock.bottom", "stock.top"}));
  }
}

CAD_TEST(argument_errors) {
  // A name with a range: a contour is one cut.
  CAD_CHECK(failed(run(contour(kRect, "outline[1..2]")), m::RunError::count, "op"));
  {  // the setup: missing, unknown
    const Run a = run(contour("    profile rect(center: (50, 30), size: (w, 50))\n"));
    CAD_CHECK(a.ok && a.r.error == m::RunError::setup && a.r.arg == m::ArgError::missing && a.state.names == a.before);
    const Run b = run(contour("    setup left\n    profile rect(center: (50, 30), size: (w, 50))\n"));
    CAD_CHECK(failed(b, m::RunError::setup, "setup") && b.r.arg != m::ArgError::none);
  }
  {  // the profile and corner_radius, as read_profile_shape reports them
    const Run a = run(contour("    setup top\n    profile ring(center: (50, 30), diameter: 40)\n"));
    CAD_CHECK(failed(a, m::RunError::profile, "profile") && a.r.profile == m::ProfileError::unknown_shape);
    const Run b = run(contour("    setup top\n"));
    CAD_CHECK(failed(b, m::RunError::profile, "op") && b.r.profile == m::ProfileError::missing);
    const Run c = run(contour(std::string(kRect) + "    corner_radius 0\n"));
    CAD_CHECK(failed(c, m::RunError::argument, "corner_radius") && c.r.expr != 0u);
    const Run d = run(contour("    setup top\n    profile circle(center: (50, 30), diameter: 50)\n    corner_radius 3\n"));
    CAD_CHECK(failed(d, m::RunError::argument, "corner_radius") && d.r.arg == m::ArgError::bad_form);
  }
  // The order: the name's range, the setup, the profile — each before the body is looked at.
  CAD_CHECK(failed(run(contour("    profile ring(1)\n", "o[1..2]"), true), m::RunError::count, "op"));
  CAD_CHECK(run(contour("    profile ring(1)\n"), true).r.error == m::RunError::setup);
  CAD_CHECK(failed(run(contour("    setup top\n    profile ring(1)\n"), true), m::RunError::profile, "profile"));
}

CAD_TEST(op_errors) {
  // The values of the enum are fixed: the report prints them by name from a table.
  CAD_CHECK(static_cast<int>(C::none) == 0 && static_cast<int>(C::not_block) == 1 && static_cast<int>(C::solid) == 2 &&
            static_cast<int>(C::outside) == 3);
  // A stock with a round pocket in it is no block; the body is looked at before the shape is built.
  CAD_CHECK(refused(run(contour(kRect), true), C::not_block));
  CAD_CHECK(refused(run(contour(std::string(kRect) + "    corner_radius 25\n"), true), C::not_block));
  // A shape that cannot be built: the radius leaves the short side no straight part.
  CAD_CHECK(refused(run(contour(std::string(kRect) + "    corner_radius 25\n")), C::solid));
  CAD_CHECK(refused(run(contour("    setup top\n    profile polygon((10, 10), (90, 50), (90, 10), (10, 50))\n")), C::solid));
  // ... and that is reported before the fit: this rect is both too big and unroundable.
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 30), size: (200, 50))\n    corner_radius 25\n")),
                    C::solid));
  // The profile must lie strictly inside the block's cross-section, by more than tol on each side.
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 30), size: (100, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 30), size: (90, 60))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (56, 30), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 24), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (44, 30), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 36), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 30), size: (300, 200))\n")), C::outside));
  // Touching one side only, each of the four in turn.
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (45, 30), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (55, 30), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 25), size: (90, 50))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 35), size: (90, 50))\n")), C::outside));
  // 1e-6 short of the side is not more than tol; 1e-5 short is.
  CAD_CHECK(refused(run(contour("    setup top\n    profile rect(center: (50, 30), size: (99.999998, 50))\n")), C::outside));
  CAD_CHECK(built(run(contour("    setup top\n    profile rect(center: (50, 30), size: (99.99998, 50))\n"))));
  // An arc counts by where it reaches, not by its end points: a circle's only vertex is at its +u
  // side, and this circle crosses the stock's Y sides.
  CAD_CHECK(refused(run(contour("    setup top\n    profile circle(center: (50, 30), diameter: 70)\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup top\n    profile circle(center: (50, 30), diameter: 60)\n")), C::outside));
  CAD_CHECK(built(run(contour("    setup top\n    profile circle(center: (50, 30), diameter: 59.9)\n"))));
  CAD_CHECK(refused(run(contour("    setup top\n    profile slot(center: (50, 30), size: (100, 30))\n")), C::outside));
  // From a side the cross-section is the other two axes: 16 high fits Z (20), 21 does not.
  CAD_CHECK(refused(run(contour("    setup right\n    profile rect(center: (30, 10), size: (50, 21))\n")), C::outside));
  CAD_CHECK(refused(run(contour("    setup right\n    profile rect(center: (30, 10), size: (61, 16))\n")), C::outside));
}
