// diff_impact_test.cpp — acceptance tests for T-352: the mates a part change breaks in the
// assemblies named to `cad diff`, from the texts of the two part files and of the assemblies
// (cad/cli/diff_impact.hpp: AsmText, diff_impact; SPEC §6.4, D-041, D-043).
//
// - both sides of the part are built and each assembly gives its lines, in the order given; the
//   part is matched by the NEW side's name;
// - no assembly: nothing is parsed or built, status 0;
// - a side that does not parse, is not a part or does not build: status 2 and its line, the old
//   side first; an assembly that cannot be read: status 2, its line, and no line of an earlier one.
#include "cad/cli/diff_impact.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

namespace c = cad::cli;

namespace {

// A block 100 x 60 x 20, with a drilled hole named `hole` when it is not empty.
std::string box(const std::string& hole) {
  std::string s = "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n";
  if (!hole.empty()) {
    s += "  setup top { access +Z }\n  op hole \"" + hole + "\" {\n    setup top\n    type drilled\n"
         "    diameter 6\n    depth 10\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
  }
  return s + "}\n";
}

// An assembly that uses `use_path` as its box and mates the box's hole `hole` to a pin.
std::string assembly(const std::string& use_path, const std::string& hole) {
  return "assembly \"e\" {\n  use part box from \"" + use_path + "\"\n  use part pin from \"pin.part\"\n"
         "  instance box \"base\" at(0, 0, 0)\n  instance pin \"dowel\" at(50, 30, 0)\n"
         "  mate concentric(base." + hole + ".bore, dowel.pin.side[1])\n}\n";
}

bool lines(const c::MateImpact& r, const std::string& out) {
  return r.status == 0 && r.err.empty() && r.out == out;
}

bool stops(const c::MateImpact& r, const std::string& err) {
  return r.status == 2 && r.out.empty() && r.err == err;
}

const char* kArrow = "\xE2\x86\x94";

}  // namespace

CAD_TEST(each_assembly_in_the_order_given) {
  const std::vector<c::AsmText> asms = {
      {"z/rig.asm", assembly("../parts/box.part", "m")},      // uses the part, mate breaks
      {"other.asm", assembly("box.part", "m")},               // another box.part: not this file
      {"keeps.asm", assembly("parts/box.part", "q")},         // uses it, but q never existed
      {"a.asm", assembly("./parts/box.part", "m")}};          // uses it, mate breaks
  const c::MateImpact r = c::diff_impact(box("m"), "old/box.part", box(""), "parts/box.part", asms);
  CAD_CHECK(lines(r, std::string("breaks mate base") + kArrow + "dowel in z/rig.asm\n" +
                         "breaks mate base" + kArrow + "dowel in a.asm\n"));
  // The part is matched by the new side's name, not the old side's.
  CAD_CHECK(lines(c::diff_impact(box("m"), "parts/box.part", box(""), "tmp/new.part", asms), ""));
  // Old and new are not interchangeable: a hole added breaks nothing.
  CAD_CHECK(lines(c::diff_impact(box(""), "old/box.part", box("m"), "parts/box.part", asms), ""));
  // The hole renamed breaks the same mates.
  CAD_CHECK(c::diff_impact(box("m"), "old/box.part", box("n"), "parts/box.part", asms).out == r.out);
}

CAD_TEST(no_assembly_nothing_is_looked_at) {
  // Neither side is parsed: text that is not a part file at all is not an error here.
  CAD_CHECK(lines(c::diff_impact("garbage (", "a.part", "more garbage {", "b.part", {}), ""));
}

CAD_TEST(a_part_side_that_cannot_be_built) {
  const std::vector<c::AsmText> asms = {{"e.asm", assembly("b.part", "m")}};
  const std::string good = box("m");
  CAD_CHECK(stops(c::diff_impact("part \"p\" {\n", "a.part", good, "b.part", asms),
                  "a.part:2:1: error: expected '}'\n"));
  CAD_CHECK(stops(c::diff_impact(good, "a.part", "part \"p\" {\n", "b.part", asms),
                  "b.part:2:1: error: expected '}'\n"));
  // Both wrong: the old side is the one reported.
  CAD_CHECK(stops(c::diff_impact("part \"p\" {\n", "a.part", "part \"q\" {\n\n", "b.part", asms),
                  "a.part:2:1: error: expected '}'\n"));
  CAD_CHECK(stops(c::diff_impact("assembly \"e\" {\n}\n", "a.part", good, "b.part", asms),
                  "a.part:1:1: error: not a part\n"));
  CAD_CHECK(stops(c::diff_impact(good, "a.part", "\n  assembly \"e\" {\n}\n", "b.part", asms),
                  "b.part:2:3: error: not a part\n"));
  // A part that parses but does not build: the line `cad build` prints for it.
  const c::MateImpact nb = c::diff_impact(good, "a.part", "part \"p\" {\n  units mm\n}\n", "b.part", asms);
  CAD_CHECK(nb.status == 2 && nb.out.empty() && nb.err.starts_with("b.part:1:1: error: ") &&
            nb.err.ends_with("\n"));
  const c::MateImpact ob = c::diff_impact("part \"p\" {\n  units mm\n}\n", "a.part", good, "b.part", asms);
  CAD_CHECK(ob.status == 2 && ob.out.empty() && ob.err.starts_with("a.part:1:1: error: "));
}

CAD_TEST(an_assembly_that_cannot_be_read) {
  const std::vector<c::AsmText> asms = {{"a.asm", assembly("b.part", "m")},
                                        {"bad.asm", "assembly \"e\" {\n"},
                                        {"c.asm", "part \"p\" {\n}\n"}};
  // The first assembly had a line; the failure of the second leaves none of it.
  CAD_CHECK(stops(c::diff_impact(box("m"), "a.part", box(""), "b.part", asms),
                  "bad.asm:2:1: error: expected '}'\n"));
  const std::vector<c::AsmText> not_asm = {{"c.asm", "part \"p\" {\n}\n"}};
  CAD_CHECK(stops(c::diff_impact(box("m"), "a.part", box(""), "b.part", not_asm),
                  "c.asm:1:1: error: not an assembly\n"));
  // A part side that cannot be built is reported before a bad assembly.
  CAD_CHECK(stops(c::diff_impact("part \"p\" {\n", "a.part", box(""), "b.part", not_asm),
                  "a.part:2:1: error: expected '}'\n"));
}
