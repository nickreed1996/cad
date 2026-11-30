// build_removed_test.cpp — acceptance tests for T-423: build_part keeps the history of removed face names
// (BuildResult::removed; cad/model/build.hpp; D-063 point 1).
//
// - a face mill removes stock.top; a contour removes the four stock sides, in face order, op by op;
// - pockets, holes and an extrude part remove nothing;
// - on failure the list holds the ops before the failing one; each entry names its op's index and
//   statement.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace md = cad::model;

namespace {

struct Built {
  l::SyntaxTree tree;
  md::BuildResult r;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d)) return b;
  b.r = md::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

const std::string kHead =
    "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n";
const std::string kFaceMill = "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n";
const std::string kContour =
    "  op contour \"outer\" {\n    setup top\n    profile rect(center: (50, 30), size: (90, 50))\n  }\n";
const std::string kPocket =
    "  op pocket \"win\" {\n    setup top\n    profile rect(center: (50, 30), size: (20, 10))\n    depth 5\n  }\n";
const std::string kHoles =
    "  op hole \"m[1..2]\" {\n    setup top\n    type drilled\n    diameter 6\n    depth 10\n"
    "    pattern grid(origin: (20, 20), pitch: (60, 1), count: (2, 1))\n  }\n";

// The op name (argument 1) of an entry's statement.
std::string_view op_name(const Built& b, const md::RemovedFace& x) {
  const l::Statement& st = b.tree.statements[static_cast<std::size_t>(x.stmt)];
  if (st.keyword != "op" || st.args.size() < 2) return {};
  return b.tree.exprs[static_cast<std::size_t>(st.args[1])].text;
}

}  // namespace

CAD_TEST(face_mill_and_contour) {
  const Built b = build(kHead + kFaceMill + kContour + kPocket + "}\n");
  CAD_REQUIRE(b.r.error == md::BuildError::none);
  CAD_REQUIRE(b.r.removed.size() == 5u);
  CAD_CHECK(b.r.removed[0].name == "stock.top" && b.r.removed[0].op == 0u && op_name(b, b.r.removed[0]) == "top_face");
  const char* sides[] = {"stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]"};
  for (std::size_t k = 0; k < 4; ++k) {
    CAD_CHECK(b.r.removed[k + 1].name == sides[k]);
    CAD_CHECK(b.r.removed[k + 1].op == 1u && op_name(b, b.r.removed[k + 1]) == "outer");
  }
}

CAD_TEST(a_second_face_mill_removes_the_first_floor) {
  const Built b = build(kHead + kFaceMill + kPocket + "  op face_mill \"fm2\" {\n    setup top\n    depth 2\n  }\n}\n");
  CAD_REQUIRE(b.r.error == md::BuildError::none);
  CAD_REQUIRE(b.r.removed.size() == 2u);
  CAD_CHECK(b.r.removed[0].name == "stock.top" && b.r.removed[0].op == 0u);
  CAD_CHECK(b.r.removed[1].name == "top_face.floor" && b.r.removed[1].op == 2u && op_name(b, b.r.removed[1]) == "fm2");
}

CAD_TEST(nothing_removed) {
  const Built a = build(kHead + kPocket + kHoles + "}\n");
  CAD_REQUIRE(a.r.error == md::BuildError::none);
  CAD_CHECK(a.r.removed.empty());
  const Built e = build("part \"e\" {\n  units mm\n  op extrude \"plate\" {\n    profile rect(center: (0, 0), size: (40, 20))\n"
                        "    height 5\n  }\n}\n");
  CAD_REQUIRE(e.r.error == md::BuildError::none);
  CAD_CHECK(e.r.removed.empty());
}

CAD_TEST(on_failure) {
  // The chamfer names the face the face mill removed: the build stops at op 1, the history has op 0.
  const Built b = build(kHead + kFaceMill + "  op chamfer \"c\" {\n    edge stock.top & stock.side[-Y]\n    size 1\n  }\n" +
                        kContour + "}\n");
  CAD_REQUIRE(b.r.error == md::BuildError::op);
  CAD_CHECK(b.r.op == 1u);
  CAD_REQUIRE(b.r.removed.size() == 1u);
  CAD_CHECK(b.r.removed[0].name == "stock.top" && b.r.removed[0].op == 0u && op_name(b, b.r.removed[0]) == "top_face");
  // A part whose only op is refused (here for a statement a contour does not take) has no history.
  const Built c = build(kHead + "  op contour \"outer\" {\n    setup top\n    profile rect(center: (50, 30), size: (90, 50))\n"
                        "    depth 0\n  }\n}\n");
  CAD_CHECK(c.r.error != md::BuildError::none && c.r.removed.empty());
}
