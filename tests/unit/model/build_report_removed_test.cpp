// build_report_removed_test.cpp — acceptance tests for T-424: the error line of a reference to a face
// that is not there says what the name is (cad/model/build_report.hpp; D-063 points 2 to 4).
//
// - a removed face: "<name> was removed by op "<op>"; candidates: ..." — the remover's own faces first,
//   then faces of the same role, in face order, at most five; no "candidates" when there are none;
// - a name never there: "no face named <name>";
// - chamfer, edge_break and fillet alike, on either side of the `&`; other errors unchanged.
#include "cad/model/build_report.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace l = cad::lang;
namespace md = cad::model;

namespace {

std::string line(const std::string& src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return "parse failed";
  const md::BuildResult r = md::build_part(tree, tree.root, 1e-6);
  if (r.error == md::BuildError::none) return "built";
  return md::build_error_line(tree, r, "p.part");
}

const std::string kHead =
    "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n";  // lines 1-4
const std::string kFaceMill = "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n";                  // lines 5-8
const std::string kPocket =
    "  op pocket \"p\" {\n    setup top\n    profile rect(center: (50, 30), size: (20, 10))\n    depth 5\n  }\n";

}  // namespace

CAD_TEST(removed_by_a_face_mill) {
  CAD_CHECK(line(kHead + kFaceMill + "  op chamfer \"c\" {\n    edge stock.top & stock.side[-Y]\n    size 1\n  }\n}\n") ==
            "p.part:10:10: error: op \"c\": op: unknown_face: stock.top was removed by op \"top_face\"; candidates: "
            "top_face.floor\n");
  // The right-hand side, and a fillet.
  CAD_CHECK(line(kHead + kFaceMill + "  op fillet \"f\" {\n    edge stock.side[-Y] & stock.top\n    radius 2\n  }\n}\n") ==
            "p.part:10:27: error: op \"f\": op: unknown_face: stock.top was removed by op \"top_face\"; candidates: "
            "top_face.floor\n");
  // edge_break, which also has a setup.
  CAD_CHECK(line(kHead + kFaceMill + "  op edge_break \"e\" {\n    setup top\n    edge stock.top & stock.side[-Y]\n"
                 "    size 1\n  }\n}\n") ==
            "p.part:11:10: error: op \"e\": op: unknown_face: stock.top was removed by op \"top_face\"; candidates: "
            "top_face.floor\n");
}

CAD_TEST(candidates_order_and_limit) {
  // The second face mill removes the first one's floor: its own floor first, then the pocket's floor
  // (the same role), though the pocket's face comes first in the part.
  CAD_CHECK(line(kHead + kFaceMill + kPocket + "  op face_mill \"fm2\" {\n    setup top\n    depth 2\n  }\n" +
                 "  op chamfer \"c\" {\n    edge top_face.floor & stock.side[-Y]\n    size 1\n  }\n}\n") ==
            "p.part:19:10: error: op \"c\": op: unknown_face: top_face.floor was removed by op \"fm2\"; candidates: "
            "fm2.floor, p.floor\n");
  // A six-sided contour makes six walls: five are listed.
  CAD_CHECK(line(kHead + "  op contour \"outer\" {\n    setup top\n"
                 "    profile polygon((10, 5), (90, 5), (95, 30), (90, 55), (10, 55), (5, 30))\n  }\n" +
                 "  op chamfer \"c\" {\n    edge stock.side[+X] & stock.bottom\n    size 1\n  }\n}\n") ==
            "p.part:10:10: error: op \"c\": op: unknown_face: stock.side[+X] was removed by op \"outer\"; candidates: "
            "outer.wall[1], outer.wall[2], outer.wall[3], outer.wall[4], outer.wall[5]\n");
  // A rect contour: its walls are named by direction, and none has the role side[+X].
  CAD_CHECK(line(kHead + "  op contour \"outer\" {\n    setup top\n    profile rect(center: (50, 30), size: (90, 50))\n  }\n" +
                 "  op chamfer \"c\" {\n    edge stock.side[+X] & stock.bottom\n    size 1\n  }\n}\n") ==
            "p.part:10:10: error: op \"c\": op: unknown_face: stock.side[+X] was removed by op \"outer\"; candidates: "
            "outer.wall[-Y], outer.wall[+X], outer.wall[+Y], outer.wall[-X]\n");
}

CAD_TEST(never_there) {
  CAD_CHECK(line(kHead + kFaceMill + "  op chamfer \"c\" {\n    edge stock.topp & stock.side[-Y]\n    size 1\n  }\n}\n") ==
            "p.part:10:10: error: op \"c\": op: unknown_face: no face named stock.topp\n");
  // Not removed and not there: a name of a later op.
  CAD_CHECK(line(kHead + "  op chamfer \"c\" {\n    edge p.floor & stock.side[-Y]\n    size 1\n  }\n" + kPocket + "}\n") ==
            "p.part:6:10: error: op \"c\": op: unknown_face: no face named p.floor\n");
}

CAD_TEST(other_errors_unchanged) {
  CAD_CHECK(line(kHead + "  op chamfer \"c\" {\n    edge stock.top & stock.top\n    size 1\n  }\n}\n") ==
            "p.part:6:10: error: op \"c\": op: same_face\n");
  CAD_CHECK(line(kHead + "  op chamfer \"c\" {\n    edge stock.top & stock.bottom\n    size 1\n  }\n}\n") ==
            "p.part:6:10: error: op \"c\": op: no_edge\n");
}
