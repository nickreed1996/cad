// mate_impact_test.cpp — acceptance tests for T-350: the mates of one assembly file that a change
// to one part file breaks, from the assembly's text (cad/cli/mate_impact.hpp: MateImpact,
// mate_impact; SPEC §6.4, D-041, D-042).
//
// - the uses that name the changed file are found by path, from the assembly's folder, whatever
//   the spelling; their broken mates give one line each, in the order of the mate statements;
// - an assembly that does not use the file, or whose mates survive, gives no line and status 0;
// - a file used under two names: each mate is listed once;
// - an assembly that cannot be read: status 2 and one error line, in the fixed order.
#include "cad/cli/mate_impact.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_ops.hpp"

namespace c = cad::cli;
namespace l = cad::lang;
namespace m = cad::model;

namespace {

// A block 100 x 60 x 20, with a drilled hole named `hole` when it is not empty.
m::PartState box(const std::string& hole) {
  std::string s = "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n";
  if (!hole.empty()) {
    s += "  setup top { access +Z }\n  op hole \"" + hole + "\" {\n    setup top\n    type drilled\n"
         "    diameter 6\n    depth 10\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
  }
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(s + "}\n"), tree, d));
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == m::BuildError::none);
  return r.state;
}

const char* kAsm =
    "assembly \"e\" {\n"                                             // 1
    "  use part box from \"parts/box.part\"\n"                       // 2
    "  use part plate from \"plate.part\"\n"                         // 3
    "  use part pin from \"../lib/pin.part\"\n"                      // 4
    "  instance box \"base\" at(0, 0, 0)\n"                          // 5
    "  instance plate \"lid\" at(0, 0, 20)\n"                        // 6
    "  instance pin \"dowel\" at(50, 30, 0)\n"                       // 7
    "  instance box \"spare\" at(200, 0, 0)\n"                       // 8
    "  mate coincident(base.stock.top, lid.stock.bottom)\n"          // 9
    "  mate concentric(spare.m.bore, dowel.pin.side[1])\n"           // 10
    "  mate concentric(lid.m.bore, dowel.m.bore)\n"                  // 11
    "  mate concentric(base.m.bore, dowel.pin.side[1])\n"            // 12
    "}\n";

c::MateImpact impact(const std::string& asm_name, const std::string& part_path) {
  static const m::PartState before = box("m");
  static const m::PartState after = box("");
  return c::mate_impact(kAsm, asm_name, part_path, before, after);
}

bool lines(const c::MateImpact& r, const std::string& out) {
  return r.status == 0 && r.err.empty() && r.out == out;
}

bool stops(const std::string& text, const std::string& line) {
  const m::PartState s = box("m");
  const c::MateImpact r = c::mate_impact(text, "w/e.asm", "w/a.part", s, box(""));
  return r.status == 2 && r.out.empty() && r.err == line;
}

}  // namespace

CAD_TEST(the_broken_mates_of_the_changed_part) {
  // The box changed: the two mates that name its hole, in the order they are written.
  CAD_CHECK(lines(impact("asm/e.asm", "asm/parts/box.part"),
                  "breaks mate spare\xE2\x86\x94" "dowel in asm/e.asm\n"
                  "breaks mate base\xE2\x86\x94" "dowel in asm/e.asm\n"));
  // The same change seen as a change of the plate, and of the pin (which is outside the folder).
  CAD_CHECK(lines(impact("asm/e.asm", "asm/plate.part"), "breaks mate lid\xE2\x86\x94" "dowel in asm/e.asm\n"));
  CAD_CHECK(lines(impact("asm/e.asm", "lib/pin.part"), "breaks mate lid\xE2\x86\x94" "dowel in asm/e.asm\n"));
  // An assembly with no folder: the uses are as written.
  CAD_CHECK(lines(impact("e.asm", "parts/box.part"),
                  "breaks mate spare\xE2\x86\x94" "dowel in e.asm\nbreaks mate base\xE2\x86\x94" "dowel in e.asm\n"));
  CAD_CHECK(lines(impact("e.asm", "../lib/pin.part"), "breaks mate lid\xE2\x86\x94" "dowel in e.asm\n"));
}

CAD_TEST(paths_are_compared_by_their_normal_text) {
  const std::string two = "breaks mate spare\xE2\x86\x94" "dowel in ./asm/e.asm\n"
                          "breaks mate base\xE2\x86\x94" "dowel in ./asm/e.asm\n";
  // The assembly's name is copied as given; both sides of the comparison are normalised.
  CAD_CHECK(lines(impact("./asm/e.asm", "asm/parts/box.part"), two));
  CAD_CHECK(lines(impact("./asm/e.asm", "asm//parts/./box.part"), two));
  CAD_CHECK(lines(impact("./asm/e.asm", "x/../asm/parts/box.part"), two));
  // Not this assembly's part: no line, and that is not an error.
  CAD_CHECK(lines(impact("asm/e.asm", "parts/box.part"), ""));
  CAD_CHECK(lines(impact("asm/e.asm", "asm/parts/Box.part"), ""));
  CAD_CHECK(lines(impact("asm/e.asm", "asm/box.part"), ""));
  CAD_CHECK(lines(impact("asm/e.asm", "asm/lib/pin.part"), ""));
  CAD_CHECK(lines(impact("asm/e.asm", ""), ""));
}

CAD_TEST(nothing_broken) {
  const m::PartState with = box("m");
  // The part did not lose a face the mates name.
  CAD_CHECK(lines(c::mate_impact(kAsm, "asm/e.asm", "asm/parts/box.part", with, with), ""));
  CAD_CHECK(lines(c::mate_impact(kAsm, "asm/e.asm", "asm/parts/box.part", box(""), with), ""));
  // No mates, no uses.
  CAD_CHECK(lines(c::mate_impact("assembly \"e\" {\n}\n", "e.asm", "a.part", with, box("")), ""));
}

CAD_TEST(one_file_under_two_names) {
  // Both uses name the changed file; the mate between their instances is listed once, and the
  // order is the mates', not the uses'.
  const std::string text =
      "assembly \"e\" {\n"
      "  use part a from \"box.part\"\n"
      "  use part other from \"plate.part\"\n"
      "  use part b from \"./box.part\"\n"
      "  instance b \"second\" at(0, 0, 0)\n"
      "  instance a \"first\" at(0, 0, 20)\n"
      "  instance other \"lid\" at(0, 0, 40)\n"
      "  mate concentric(second.m.bore, lid.m.bore)\n"
      "  mate concentric(first.m.bore, second.m.bore)\n"
      "  mate concentric(lid.m.bore, first.m.bore)\n"
      "}\n";
  const m::PartState before = box("m");
  CAD_CHECK(lines(c::mate_impact(text, "e.asm", "box.part", before, box("")),
                  "breaks mate second\xE2\x86\x94lid in e.asm\n"
                  "breaks mate first\xE2\x86\x94second in e.asm\n"
                  "breaks mate lid\xE2\x86\x94" "first in e.asm\n"));
}

CAD_TEST(an_assembly_that_cannot_be_read) {
  CAD_CHECK(stops("assembly \"e\" {\n", "w/e.asm:2:1: error: expected '}'\n"));
  CAD_CHECK(stops("part \"p\" {\n  units mm\n}\n", "w/e.asm:1:1: error: not an assembly\n"));
  CAD_CHECK(stops("assembly \"e\" {\n  use part a from \"a.step\"\n}\n", "w/e.asm:2:3: error: use: bad_path\n"));
  CAD_CHECK(stops("assembly \"e\" {\n  use part a from \"a.part\"\n  instance b \"i\" at(0, 0, 0)\n}\n",
                  "w/e.asm:3:3: error: instance: unknown_part\n"));
  CAD_CHECK(stops("assembly \"e\" {\n  use part a from \"a.part\"\n  instance a \"i\" at(0, 0, 0)\n"
                  "  mate concentric(i.m.bore, j.m.bore)\n}\n",
                  "w/e.asm:4:29: error: mate: unknown_instance\n"));
  // A bad use is reported before a bad mate, although the file names the changed part.
  CAD_CHECK(stops("assembly \"e\" {\n  mate glued(a.b, c.d)\n  use part a from \"a.step\"\n}\n",
                  "w/e.asm:3:3: error: use: bad_path\n"));
}
