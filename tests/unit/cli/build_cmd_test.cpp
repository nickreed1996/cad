// build_cmd_test.cpp — acceptance tests for T-145: parse_build_args, names_text, summary_line and
// part_mesh in cad/cli/build_cmd.hpp.
//
// - the argument rules of `cad build` one by one, and the error text of each refusal;
// - names_text and summary_line exactly;
// - part_mesh on the SPEC §0 bracket: a closed, outward mesh whose volume is the bracket's with each
//   arc replaced by its chords (64 per turn); on a face it cannot mesh: the face index and the reason.
#include "cad/cli/build_cmd.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/model/build.hpp"
#include "cad/topo/body.hpp"

namespace c = cad::cli;
namespace l = cad::lang;
namespace m = cad::model;
using Args = std::vector<std::string_view>;

namespace {

std::optional<c::BuildOptions> parse(const Args& a, std::string& error) {
  return c::parse_build_args(std::span<const std::string_view>(a.data(), a.size()), error);
}

// The refusal text for a, or "OK" if a is accepted.
std::string refusal(const Args& a) {
  std::string error = "unchanged";
  const std::optional<c::BuildOptions> o = parse(a, error);
  return o ? std::string("OK") : error;
}

const char* kSpec =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  material \"6061-T6\"\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket    \"cable_slot\" {\n"
    "    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n"
    "    corner_radius 3\n"
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"
    "    setup top\n"
    "    type tapped \"M5x0.8\"\n"
    "    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
    "  }\n"
    "}\n";

}  // namespace

CAD_TEST(arguments) {
  std::string error = "unchanged";
  {
    const std::optional<c::BuildOptions> o = parse(Args{"bracket.part"}, error);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "bracket.part" && o->stl.empty() && !o->names && error == "unchanged");
  }
  {
    const std::optional<c::BuildOptions> o = parse(Args{"--names", "-o", "out.stl", "b.part"}, error);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "b.part" && o->stl == "out.stl" && o->names);
  }
  {  // -o takes the next argument whatever it is; --names twice is the same as once
    const std::optional<c::BuildOptions> o = parse(Args{"b.part", "-o", "-x.stl", "--names", "--names"}, error);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "b.part" && o->stl == "-x.stl" && o->names);
  }
  {  // after --, everything is a file
    const std::optional<c::BuildOptions> o = parse(Args{"--", "-odd.part"}, error);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "-odd.part" && o->stl.empty() && !o->names);
  }
  {  // -o before -- still works; --names after -- is a file
    const std::optional<c::BuildOptions> o = parse(Args{"-o", "x.stl", "--", "--names"}, error);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "--names" && o->stl == "x.stl" && !o->names);
  }
  CAD_CHECK(error == "unchanged");
  CAD_CHECK(refusal(Args{}) == "no input file");
  CAD_CHECK(refusal(Args{"--names"}) == "no input file");
  CAD_CHECK(refusal(Args{"a.part", "b.part"}) == "more than one input file");
  CAD_CHECK(refusal(Args{"a.part", "--", "b.part"}) == "more than one input file");
  CAD_CHECK(refusal(Args{"a.part", "-o"}) == "option '-o' needs a file name");
  CAD_CHECK(refusal(Args{"-o", "x.stl", "a.part", "-o", "y.stl"}) == "option '-o' given twice");
  CAD_CHECK(refusal(Args{"a.part", "-v"}) == "unknown option '-v'");
  CAD_CHECK(refusal(Args{"-", "a.part"}) == "unknown option '-'");
  CAD_CHECK(refusal(Args{"--check", "a.part"}) == "unknown option '--check'");
  // The first problem in order wins.
  CAD_CHECK(refusal(Args{"-q", "a.part", "b.part"}) == "unknown option '-q'");
  CAD_CHECK(refusal(Args{"a.part", "b.part", "-q"}) == "more than one input file");
}

CAD_TEST(text) {
  const std::vector<std::string> names = {"stock.bottom", "top_face.floor", "mount[1].bore"};
  CAD_CHECK(c::names_text(names) == "stock.bottom\ntop_face.floor\nmount[1].bore\n");
  CAD_CHECK(c::names_text(std::vector<std::string>{}).empty());
  CAD_CHECK(c::summary_line("bracket", 23, 110000.12349) == "bracket: 23 faces, volume 110000.123 mm^3\n");
  CAD_CHECK(c::summary_line("p", 0, 0.0) == "p: 0 faces, volume 0.000 mm^3\n");
  CAD_CHECK(c::summary_line("x y", 7, 2.5) == "x y: 7 faces, volume 2.500 mm^3\n");
}

CAD_TEST(bracket_mesh) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(kSpec), tree, d));
  const m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == m::BuildError::none);
  const c::PartMesh pm = c::part_mesh(r.state.body);
  CAD_REQUIRE(pm.ok);
  CAD_CHECK(pm.error.empty());
  CAD_CHECK(cad::mesh::is_closed_oriented(pm.mesh));
  // The milled block, less the pocket and the four holes, each arc replaced by its chords: a quarter
  // corner of radius 3 by 16 chords, a hole circle of radius 2.1 by 64.
  const double q = std::numbers::pi / 32.0;
  const double corner_cut = 9.0 - 0.5 * 16.0 * 9.0 * std::sin(q);  // square minus chorded quarter
  const double pocket = (40.0 * 12.0 - 4.0 * corner_cut) * 8.0;
  const double hole = 0.5 * 64.0 * 2.1 * 2.1 * std::sin(q) * 10.0;
  const double want = 100.0 * 60.0 * 19.0 - pocket - 4.0 * hole;
  CAD_CHECK(std::fabs(cad::mesh::mesh_volume(pm.mesh) - want) < 1e-6);
  // A face of a kind the mesher does not know: the face and the reason, and no mesh.
  cad::topo::Body bad = r.state.body;
  bad.faces[3].surface.kind = cad::topo::SurfaceKind::none;
  const c::PartMesh pb = c::part_mesh(bad);
  CAD_CHECK(!pb.ok && pb.error == "cannot mesh face 3: unsupported_face" && pb.mesh.tris.empty());
}
