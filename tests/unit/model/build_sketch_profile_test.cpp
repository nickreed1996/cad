// build_sketch_profile_test.cpp — acceptance tests for T-379: `profile sketch(<name>)` in `op pocket`
// and `op extrude` (cad/model/run_pocket.hpp, run_extrude.hpp; D-050).
//
// - a pocket whose profile is a sketch is the pocket of the polygon the solved sketch gives: same
//   faces, same names, same volume; with and without corner_radius;
// - the same for an extrude, in a part with no process (the sketch is written before the extrude);
// - the sketch's refusals as a profile stop the op with RunError::profile, by name;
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

// A rectangle 40 x 30 with its first corner at (30, 15), drawn roughly; counter-clockwise.
const char* const kOutline =
    "  op sketch \"outline\" {\n    point a(30, 15)\n    point b(68, 16)\n    point c(71, 44)\n    point d(29, 46)\n"
    "    line a b\n    line b c\n    line c d\n    line d a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    vertical e4\n"
    "    distance e1 40\n    distance e2 30\n  }\n";
const char* const kPolygon = "polygon((30, 15), (70, 15), (70, 45), (30, 45))";

std::string pocket(std::string_view profile, std::string_view more = "") {
  return "  op pocket \"win\" {\n    setup top\n    profile " + std::string(profile) + "\n    depth 8\n" + std::string(more) + "  }\n";
}

std::string extrude(std::string_view profile) {
  return "  op extrude \"body\" {\n    plane XY\n    offset 0\n    profile " + std::string(profile) + "\n    height 10\n  }\n";
}

bool profile_refused(const Built& b, m::ProfileError e, std::size_t op, std::string_view message) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::profile &&
         b.r.run.profile == e && b.tree.statements[b.r.run.stmt].keyword == "profile" &&
         m::build_message(b.tree, b.r) == message;
}

}  // namespace

CAD_TEST(pocket_from_a_sketch) {
  const Built poly = build(block(pocket(kPolygon)));
  CAD_REQUIRE(ok(poly));
  CAD_CHECK(std::fabs(volume(poly) - (120000.0 - 40.0 * 30.0 * 8.0)) < 1e-6);
  {
    const Built sk = build(block(std::string(kOutline) + pocket("sketch(outline)")));
    CAD_REQUIRE(ok(sk));
    CAD_CHECK(same_part(sk, poly));
    CAD_CHECK(std::fabs(volume(sk) - (120000.0 - 40.0 * 30.0 * 8.0)) < 1e-4);
  }
  {  // With corner_radius the outline's corners are rounded, as for a polygon.
    const Built rp = build(block(pocket(kPolygon, "    corner_radius 4\n")));
    const Built rs = build(block(std::string(kOutline) + pocket("sketch(outline)", "    corner_radius 4\n")));
    CAD_REQUIRE(ok(rp) && ok(rs));
    CAD_CHECK(same_part(rs, rp) && volume(rs) > volume(poly));
  }
  {  // Two pockets from one sketch is not possible (they would overlap), but two sketches and an
     // inline shape side by side are.
    const Built b = build(block(std::string(kOutline) +
                                "  op sketch \"tri\" {\n    point a(5, 5)\n    point b(20, 5)\n    point c(5, 20)\n"
                                "    line a b\n    line b c\n    line c a\n  }\n" +
                                pocket("sketch(outline)") +
                                "  op pocket \"t\" {\n    setup top\n    profile sketch(tri)\n    depth 3\n  }\n"
                                "  op pocket \"r\" {\n    setup top\n    profile rect(center: (88, 30), size: (10, 20))\n    depth 2\n    corner_radius 3\n  }\n"));
    CAD_REQUIRE(ok(b));
    const double want = 120000.0 - 40.0 * 30.0 * 8.0 - 0.5 * 15.0 * 15.0 * 3.0;
    CAD_CHECK(volume(b) < want - 300.0 && volume(b) > want - 400.0);  // minus the rounded rect, just under 400
  }
}

CAD_TEST(extrude_from_a_sketch) {
  const Built poly = build(std::string("part \"e\" {\n  units mm\n") + extrude(kPolygon) + "}\n");
  CAD_REQUIRE(ok(poly));
  const Built sk = build(std::string("part \"e\" {\n  units mm\n") + kOutline + extrude("sketch(outline)") + "}\n");
  CAD_REQUIRE(ok(sk));
  CAD_CHECK(same_part(sk, poly) && std::fabs(volume(sk) - 12000.0) < 1e-4);
}

CAD_TEST(refused_as_a_profile) {
  // No such sketch; the sketch below the op; a sketch that is not a closed loop.
  CAD_CHECK(profile_refused(build(block(pocket("sketch(outline)"))), m::ProfileError::unknown_sketch, 0,
                            "op \"win\": profile: unknown_sketch"));
  CAD_CHECK(profile_refused(build(block(pocket("sketch(outline)") + kOutline)), m::ProfileError::unknown_sketch, 0,
                            "op \"win\": profile: unknown_sketch"));
  CAD_CHECK(profile_refused(build(block("  op sketch \"o\" {\n    point a(5, 5)\n    point b(20, 5)\n    point c(5, 20)\n"
                                        "    line a b\n    line b c\n  }\n" +
                                        pocket("sketch(o)"))),
                            m::ProfileError::sketch_open, 1, "op \"win\": profile: sketch_open"));
  CAD_CHECK(profile_refused(build(block(std::string(kOutline) + pocket("sketch(outline, 2)"))), m::ProfileError::bad_args, 1,
                            "op \"win\": profile: bad_args"));
  CAD_CHECK(profile_refused(build(std::string("part \"e\" {\n  units mm\n") + extrude("sketch(nope)") + "}\n"),
                            m::ProfileError::unknown_sketch, 0, "op \"body\": profile: unknown_sketch"));
  {  // A sketch with an error of its own stops the build at the sketch, before the pocket is reached.
    const Built b = build(block("  op sketch \"o\" {\n    point a(5, 5)\n    fix z\n  }\n" + pocket("sketch(o)")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 0u && b.r.run.error == m::RunError::op);
  }
  // The polygon reader's own refusals are as before.
  CAD_CHECK(profile_refused(build(block(pocket("polygon((1, 2), (3, 4))"))), m::ProfileError::bad_args, 0,
                            "op \"win\": profile: bad_args"));
  CAD_CHECK(profile_refused(build(block(pocket("blob(1)"))), m::ProfileError::unknown_shape, 0,
                            "op \"win\": profile: unknown_shape"));
}
