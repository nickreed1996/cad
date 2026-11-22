// merge_check_test.cpp — acceptance tests for T-201: semantic_conflicts (cad/cli/merge_check.hpp;
// SPEC §7.2.2 "Semantic conflict"; docs/algorithms/merge.md, "Conflicts").
//
// The part is SPEC §0's bracket with its pocket's depth and corner radius as the two edits.
// - nothing wrong: no lines;
// - the merged part does not build though both parents do: the heading and the build's error line;
// - a check both parents passed fails in the merged part: one line per such check, in check order;
// - a check that already failed in a parent, a parent that does not build or parse, a merged text
//   that does not parse, and a file that is not a part: no lines.
#include "cad/cli/merge_check.hpp"
#include "cad_test.hpp"

#include <string>

namespace c = cad::cli;

namespace {

// The bracket with the pocket's depth and corner radius, and `extra` before the closing brace.
std::string bracket(const std::string& depth, const std::string& radius, const std::string& extra = "") {
  return "part \"bracket\" {\n"
         "  units mm\n"
         "  material \"6061-T6\"\n"
         "  process mill_3axis {\n    stock block(100, 60, 20)\n  }\n"
         "  setup top {\n    access +Z\n  }\n"
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth " + depth + "\n    corner_radius " + radius + "\n  }\n"
         "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n" +
         extra + "}\n";
}

const std::string kRib = "  op pocket \"rib\" {\n    setup top\n    profile rect(center: (50, 10), size: (10, 4))\n"
                         "    depth 2\n    corner_radius 1.6\n  }\n";

std::string ratio_line(const std::string& corner) {
  return "conflict (semantic): FAIL cable_slot.corner[" + corner +
         "]: corner_depth_ratio 8.75 > 8 (max_depth_to_radius)\n";
}

}  // namespace

CAD_TEST(nothing_wrong) {
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), bracket("8", "3"), bracket("8", "3"), "m.part").empty());
  // Each side's edit, and both together where they still pass (12 / 1.6 = 7.5 <= 8).
  CAD_CHECK(c::semantic_conflicts(bracket("12", "3"), bracket("8", "1.6"), bracket("12", "1.6"), "m.part").empty());
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3", kRib), bracket("8", "3"), bracket("8", "3", kRib), "m.part").empty());
}

CAD_TEST(merged_does_not_build) {
  // Each side added an op called rib; a merge that kept both has two ops with one name.
  const std::string got =
      c::semantic_conflicts(bracket("8", "3", kRib), bracket("8", "3", kRib), bracket("8", "3", kRib + kRib), "out.part");
  CAD_CHECK(got == "conflict (semantic): the merged part does not build\nout.part:32:3: error: op: duplicate\n");
  // The name is passed through as written.
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), bracket("8", "3"), bracket("8", "3", kRib + kRib), "a b/c.part") ==
            "conflict (semantic): the merged part does not build\na b/c.part:32:3: error: op: duplicate\n");
}

CAD_TEST(check_both_parents_passed) {
  // Ours made the pocket deeper (14 / 3 = 4.67), theirs made its corners tighter (8 / 1.6 = 5): each
  // passes; together 14 / 1.6 = 8.75 > 8 at the four corners.
  const std::string got = c::semantic_conflicts(bracket("14", "3"), bracket("8", "1.6"), bracket("14", "1.6"), "m.part");
  CAD_CHECK(got == ratio_line("+X-Y") + ratio_line("+X+Y") + ratio_line("-X+Y") + ratio_line("-X-Y"));
  // The same with the sides swapped.
  CAD_CHECK(c::semantic_conflicts(bracket("8", "1.6"), bracket("14", "3"), bracket("14", "1.6"), "m.part") == got);
}

CAD_TEST(not_a_conflict) {
  const std::string bad = bracket("14", "1.6");  // fails the ratio on its own
  // A check that already failed in ours, or in theirs: the merge did not cause it.
  CAD_CHECK(c::semantic_conflicts(bad, bracket("8", "3"), bad, "m.part").empty());
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), bad, bad, "m.part").empty());
  // A parent that does not build: nothing to compare with, even if the merged part does not build.
  const std::string twice = bracket("8", "3", kRib + kRib);
  CAD_CHECK(c::semantic_conflicts(twice, bracket("8", "3"), twice, "m.part").empty());
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), twice, twice, "m.part").empty());
  CAD_CHECK(c::semantic_conflicts(twice, bracket("8", "3"), bad, "m.part").empty());
  // A parent that does not parse.
  CAD_CHECK(c::semantic_conflicts("part \"bracket\" {", bracket("8", "3"), bad, "m.part").empty());
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), "part \"bracket\" {", twice, "m.part").empty());
  // A merged text that does not parse; a merged file that is not a part.
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), bracket("8", "3"), "part \"bracket\" {", "m.part").empty());
  CAD_CHECK(c::semantic_conflicts(bracket("8", "3"), bracket("8", "3"), "asm \"a\" {\n}\n", "m.part").empty());
  // A parent that is not a part.
  CAD_CHECK(c::semantic_conflicts("asm \"a\" {\n}\n", bracket("8", "3"), bad, "m.part").empty());
}

CAD_TEST(a_check_only_the_merged_part_has) {
  // The rib exists in ours only: its checks have no counterpart in theirs, so they are not reported
  // (they did not pass in both parents); the slot's ratio checks, which both had, are.
  const std::string tight_rib = "  op pocket \"rib\" {\n    setup top\n    profile rect(center: (50, 10), size: (10, 4))\n"
                                "    depth 14\n    corner_radius 1.6\n  }\n";
  const std::string got = c::semantic_conflicts(bracket("14", "3", kRib), bracket("8", "1.6"),
                                                bracket("14", "1.6", tight_rib), "m.part");
  CAD_CHECK(got == ratio_line("+X-Y") + ratio_line("+X+Y") + ratio_line("-X+Y") + ratio_line("-X-Y"));
}
