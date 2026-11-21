// build_report_test.cpp — acceptance tests for T-189: build_error_line, build_message and
// kBuildTolerance in cad/model/build_report.hpp, and part_mesh in cad/mesh/part_mesh.hpp — moved down
// from cli so the C API (rank 8) can use them — and the cli names forwarding to the same functions.
//
// - the moved functions give the lines cad build prints (a parse-free build failure, the bracket's mesh
//   volume) from their new homes;
// - cad::cli::build_error_line, build_message, detail::stmt_arg_text, part_mesh are the very same
//   functions (same address), PartMesh the same type, kBuildTolerance the same value.
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build_report.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

#include "cad/cli/build_cmd.hpp"
#include "cad/cli/build_errors.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/model/build.hpp"

namespace {

cad::lang::SyntaxTree parse(const std::string& src) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return tree;
}

const char* kBracket =
    "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
    "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n    corner_radius 3\n  }\n"
    "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";

}  // namespace

CAD_TEST(moved_functions) {
  CAD_CHECK(std::fabs(cad::model::kBuildTolerance - 1e-6) <= 0.0);
  const cad::lang::SyntaxTree deep = parse(
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n");
  const cad::model::BuildResult b = cad::model::build_part(deep, deep.root, cad::model::kBuildTolerance);
  CAD_REQUIRE(b.error != cad::model::BuildError::none);
  CAD_CHECK(cad::model::build_error_line(deep, b, "p.part") == "p.part:5:3: error: op \"f\": op: too_deep\n");
  CAD_CHECK(cad::model::build_message(deep, b) == "op \"f\": op: too_deep");
  CAD_CHECK(cad::model::detail::stmt_arg_text(deep, deep.root, 0) == "p");

  const cad::lang::SyntaxTree tree = parse(kBracket);
  const cad::model::BuildResult r = cad::model::build_part(tree, tree.root, cad::model::kBuildTolerance);
  CAD_REQUIRE(r.error == cad::model::BuildError::none);
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(r.state.body);
  CAD_CHECK(pm.ok && pm.error.empty());
  CAD_CHECK(std::fabs(cad::mesh::mesh_volume(pm.mesh) - 109668.881) <= 5e-4);
}

CAD_TEST(cli_forwards) {
  CAD_CHECK(&cad::cli::build_error_line == &cad::model::build_error_line);
  CAD_CHECK(&cad::cli::build_message == &cad::model::build_message);
  CAD_CHECK(&cad::cli::detail::stmt_arg_text == &cad::model::detail::stmt_arg_text);
  CAD_CHECK(&cad::cli::detail::run_detail == &cad::model::detail::run_detail);
  CAD_CHECK(&cad::cli::part_mesh == &cad::mesh::part_mesh);
  CAD_CHECK((std::is_same_v<cad::cli::PartMesh, cad::mesh::PartMesh>));
  CAD_CHECK(std::fabs(cad::cli::kBuildTolerance - cad::model::kBuildTolerance) <= 0.0);
}
