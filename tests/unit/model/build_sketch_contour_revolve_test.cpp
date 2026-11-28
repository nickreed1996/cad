// build_sketch_contour_revolve_test.cpp — acceptance tests for T-382: `profile sketch(<name>)` in
// `op contour` and `op revolve` (cad/model/profile_shape.hpp, run_revolve.hpp; D-050).
//
// - a contour whose profile is a sketch is the contour of the polygon the solved sketch gives: same
//   faces, same names, same volume; with and without corner_radius; in a part with a process and in
//   one that starts with an extrude;
// - a revolve whose profile is a sketch of (r, z) points is the revolve of that polygon;
// - the sketch's refusals as a profile stop either op with RunError::profile, by name;
// - the inline shapes are read as before.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

double volume(const Built& b) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b.r.state.body);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

// The same part: names, counts and volume (the sketch's points are solved to about 1e-9).
bool same_part(const Built& a, const Built& b) {
  return a.r.state.names == b.r.state.names && a.r.state.body.faces.size() == b.r.state.body.faces.size() &&
         a.r.state.body.vertices.size() == b.r.state.body.vertices.size() && std::fabs(volume(a) - volume(b)) < 1e-4 &&
         volume(a) > 0.0;
}

// A block 100 x 60 x 20 with setup top.
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" +
         std::string(rest) + "}\n";
}

std::string bare(std::string_view rest) { return "part \"p\" {\n  units mm\n" + std::string(rest) + "}\n"; }

// A pentagon inside the block: (10, 10), (90, 10), (90, 40), (50, 52), (10, 40); a and k are drawn
// where they are fixed, the others roughly.
const char* const kPenta =
    "  op sketch \"outline\" {\n    point a(10, 10)\n    point b(88, 11)\n    point c(91, 41)\n    point k(50, 52)\n    point d(9, 39)\n"
    "    line a b\n    line b c\n    line c k\n    line k d\n    line d a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    vertical e5\n    distance e1 80\n    distance e2 30\n"
    "    distance e5 30\n    fix k\n  }\n";
const char* const kPentaPolygon = "polygon((10, 10), (90, 10), (90, 40), (50, 52), (10, 40))";

std::string contour(std::string_view profile, std::string_view more = "") {
  return "  op contour \"outline_cut\" {\n    setup top\n    profile " + std::string(profile) + "\n" + std::string(more) + "  }\n";
}

// The shaft (r, z): radius 10 from z = 0 to 20, radius 6 from 20 to 50, drawn roughly.
const char* const kShaftSketch =
    "  op sketch \"half\" {\n    point a(0, 0)\n    point b(9, 1)\n    point c(11, 19)\n    point d(5, 21)\n"
    "    point e(7, 49)\n    point f(1, 51)\n"
    "    line a b\n    line b c\n    line c d\n    line d e\n    line e f\n    line f a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    vertical e4\n    horizontal e5\n    vertical e6\n"
    "    distance e1 10\n    distance e2 20\n    distance e3 4\n    distance e4 30\n  }\n";
const char* const kShaftPolygon = "polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))";

std::string revolve(std::string_view profile) {
  return "  op revolve \"shaft\" {\n    axis Z\n    profile " + std::string(profile) + "\n  }\n";
}

bool profile_refused(const Built& b, m::ProfileError e, std::size_t op, std::string_view message) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::profile &&
         b.r.run.profile == e && b.tree.statements[b.r.run.stmt].keyword == "profile" &&
         m::build_message(b.tree, b.r) == message;
}

}  // namespace

CAD_TEST(contour_from_a_sketch) {
  const Built poly = build(block(contour(kPentaPolygon)));
  CAD_REQUIRE(ok(poly));
  // 80 x 30 plus the triangle on top (80 wide, 12 high), 20 deep.
  CAD_CHECK(std::fabs(volume(poly) - (80.0 * 30.0 + 0.5 * 80.0 * 12.0) * 20.0) < 1e-6);
  {
    const Built sk = build(block(std::string(kPenta) + contour("sketch(outline)")));
    CAD_REQUIRE(ok(sk));
    CAD_CHECK(same_part(sk, poly));
  }
  {  // With corner_radius the outline's corners are rounded, as for a polygon.
    const Built rp = build(block(contour(kPentaPolygon, "    corner_radius 4\n")));
    const Built rs = build(block(std::string(kPenta) + contour("sketch(outline)", "    corner_radius 4\n")));
    CAD_REQUIRE(ok(rp) && ok(rs));
    CAD_CHECK(same_part(rs, rp) && volume(rs) < volume(poly));
  }
  {  // A part with no process: an extrude makes the block, the contour of the sketch trims it.
    const char* const body =
        "  setup top { access +Z }\n  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n  }\n";
    const Built pp = build(bare(std::string(body) + contour(kPentaPolygon)));
    const Built ps = build(bare(std::string(kPenta) + body + contour("sketch(outline)")));
    CAD_REQUIRE(ok(pp) && ok(ps));
    CAD_CHECK(same_part(ps, pp));
  }
}

CAD_TEST(revolve_from_a_sketch) {
  const Built poly = build(bare(revolve(kShaftPolygon)));
  CAD_REQUIRE(ok(poly));
  const Built sk = build(bare(std::string(kShaftSketch) + revolve("sketch(half)")));
  CAD_REQUIRE(ok(sk));
  CAD_CHECK(same_part(sk, poly));
  CAD_CHECK(sk.r.state.names ==
            std::vector<std::string>({"shaft.side[1]", "shaft.start", "shaft.shoulder[1]", "shaft.side[2]", "shaft.end"}));
  const double pi = 3.14159265358979323846;
  CAD_CHECK(std::fabs(volume(sk) - pi * (100.0 * 20.0 + 36.0 * 30.0)) < 0.02 * pi * (100.0 * 20.0 + 36.0 * 30.0));
  {  // The sketch may come after other sketches and the revolve may be followed by other ops.
    const Built b = build(bare("  op sketch \"other\" {\n    point p(0, 0)\n  }\n" + std::string(kShaftSketch) +
                               revolve("sketch(half)") +
                               "  setup tip { access +Z }\n"
                               "  op hole \"bore\" {\n    setup tip\n    type drilled\n    diameter 5\n    depth 12\n"
                               "    pattern grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))\n  }\n"));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 7u && b.r.state.names[5] == "bore.bore");
  }
}

CAD_TEST(refused_as_a_profile) {
  CAD_CHECK(profile_refused(build(block(contour("sketch(outline)"))), m::ProfileError::unknown_sketch, 0,
                            "op \"outline_cut\": profile: unknown_sketch"));
  CAD_CHECK(profile_refused(build(block(contour("sketch(outline)") + kPenta)), m::ProfileError::unknown_sketch, 0,
                            "op \"outline_cut\": profile: unknown_sketch"));
  CAD_CHECK(profile_refused(build(block("  op sketch \"o\" {\n    point a(5, 5)\n    point b(20, 5)\n    point c(5, 20)\n"
                                        "    line a b\n    line b c\n  }\n" +
                                        contour("sketch(o)"))),
                            m::ProfileError::sketch_open, 1, "op \"outline_cut\": profile: sketch_open"));
  CAD_CHECK(profile_refused(build(block(std::string(kPenta) + contour("sketch()"))), m::ProfileError::bad_args, 1,
                            "op \"outline_cut\": profile: bad_args"));
  CAD_CHECK(profile_refused(build(bare(revolve("sketch(half)"))), m::ProfileError::unknown_sketch, 0,
                            "op \"shaft\": profile: unknown_sketch"));
  CAD_CHECK(profile_refused(build(bare("  op sketch \"half\" {\n    point a(0, 0)\n    point b(10, 0)\n    point c(10, 20)\n"
                                       "    line a b\n    line b c\n  }\n" +
                                       revolve("sketch(half)"))),
                            m::ProfileError::sketch_open, 1, "op \"shaft\": profile: sketch_open"));
  CAD_CHECK(profile_refused(build(bare(std::string(kShaftSketch) + revolve("sketch(half, half)"))), m::ProfileError::bad_args,
                            1, "op \"shaft\": profile: bad_args"));
  // The inline readers' own refusals are as before.
  CAD_CHECK(profile_refused(build(block(contour("polygon((1, 2), (3, 4))"))), m::ProfileError::bad_args, 0,
                            "op \"outline_cut\": profile: bad_args"));
  CAD_CHECK(profile_refused(build(block(contour("blob(1)"))), m::ProfileError::unknown_shape, 0,
                            "op \"outline_cut\": profile: unknown_shape"));
  CAD_CHECK(profile_refused(build(bare(revolve("blob(1)"))), m::ProfileError::unknown_shape, 0,
                            "op \"shaft\": profile: unknown_shape"));
}
