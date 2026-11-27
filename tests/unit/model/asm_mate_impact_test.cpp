// asm_mate_impact_test.cpp — acceptance tests for T-345: the mates of an assembly that a change to
// one of its parts breaks (cad/model/asm_mate_impact.hpp: broken_mates, impact_line; SPEC §6.4,
// D-041).
//
// - a mate is broken when a face it names on an instance of the changed part was in the part
//   before and is not after; on either side; once per mate;
// - instances of other parts are not looked at, even when they name a face of the same name;
// - a face that was already missing before is not broken by this change; one that is still there
//   is not broken;
// - the line: `breaks mate base↔lid in enclosure.asm`.
#include "cad/model/asm_mate_impact.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_ops.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

m::PartState build(const std::string& src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == m::BuildError::none);
  return r.state;
}

// A block 100 x 60 x 20, with a drilled hole named `hole` when it is not empty: faces stock.top,
// stock.bottom, the sides and, with the hole, <hole>.bore and <hole>.floor.
m::PartState box(const std::string& hole) {
  std::string s = "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n";
  if (!hole.empty()) {
    s += "  setup top { access +Z }\n  op hole \"" + hole + "\" {\n    setup top\n    type drilled\n"
         "    diameter 6\n    depth 10\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
  }
  return build(s + "}\n");
}

struct Asm {
  l::SyntaxTree t;
  m::UsesResult u;
  m::InstancesResult in;
  m::MatesResult ma;
};

// use 0 = box, use 1 = plate, use 2 = pin; instances base (box), lid (plate), dowel (pin),
// spare (box).
Asm read(const std::string& mates) {
  Asm a;
  std::vector<l::Diagnostic> d;
  const std::string text =
      "assembly \"e\" {\n  use part box from \"box.part\"\n  use part plate from \"plate.part\"\n"
      "  use part pin from \"pin.part\"\n"
      "  instance box \"base\" at(0, 0, 0)\n  instance plate \"lid\" at(0, 0, 20)\n"
      "  instance pin \"dowel\" at(50, 30, 0)\n  instance box \"spare\" at(200, 0, 0)\n" +
      mates + "}\n";
  CAD_REQUIRE(l::parse_file(l::tokenize(text), a.t, d));
  a.u = m::collect_uses(a.t, a.t.root);
  CAD_REQUIRE(a.u.error == m::UsesError::none);
  a.in = m::collect_instances(a.t, a.t.root, a.u.uses);
  CAD_REQUIRE(a.in.error == m::InstancesError::none);
  a.ma = m::collect_mates(a.t, a.t.root, a.in.instances);
  CAD_REQUIRE(a.ma.error == m::MatesError::none);
  return a;
}

using Idx = std::vector<std::size_t>;

}  // namespace

CAD_TEST(a_removed_face_breaks_its_mates) {
  const m::PartState before = box("m");
  const m::PartState after = box("");
  const Asm a = read("  mate coincident(base.stock.top, lid.stock.bottom)\n"   // 0: still there
                     "  mate concentric(base.m.bore, dowel.pin.side[1])\n"     // 1: side A gone
                     "  mate concentric(dowel.pin.side[1], spare.m.bore)\n"    // 2: side B gone
                     "  mate coincident(lid.stock.top, dowel.pin.end)\n"       // 3: not this part
                     "  mate concentric(base.m.bore, spare.m.bore)\n");        // 4: both gone, once
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 0, before, after) == Idx({1, 2, 4}));
  // Nothing changed: nothing broken. The hole renamed: the same mates break.
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 0, before, before).empty());
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 0, before, box("n")) == Idx({1, 2, 4}));
  // A face added breaks nothing.
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 0, after, before).empty());
  CAD_CHECK(m::broken_mates({}, a.in.instances, 0, before, after).empty());
}

CAD_TEST(only_instances_of_the_changed_part) {
  const m::PartState before = box("m");
  const m::PartState after = box("");
  // The lid and the dowel name m.bore too, but they are instances of other parts.
  const Asm a = read("  mate concentric(lid.m.bore, dowel.m.bore)\n"          // 0
                     "  mate concentric(lid.m.bore, base.m.bore)\n"           // 1
                     "  mate concentric(dowel.m.floor, lid.stock.top)\n");    // 2
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 0, before, after) == Idx({1}));
  // The same change seen as a change of the plate (use 1) or of the pin (use 2).
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 1, before, after) == Idx({0, 1}));
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 2, before, after) == Idx({0, 2}));
  // A use no instance has.
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 3, before, after).empty());
}

CAD_TEST(already_missing_is_not_broken) {
  const m::PartState before = box("m");
  const m::PartState after = box("");
  const Asm a = read("  mate concentric(base.q.bore, dowel.pin.side[1])\n"     // 0: never there
                     "  mate concentric(base.m.floor, dowel.pin.side[1])\n"    // 1: gone
                     "  mate concentric(base.q.bore, spare.m.bore)\n");        // 2: B gone, A never there
  CAD_CHECK(m::broken_mates(a.ma.mates, a.in.instances, 0, before, after) == Idx({1, 2}));
  // An instance index past the end (a record built by hand) is skipped, not read.
  std::vector<m::MateRecord> odd = a.ma.mates;
  odd[1].a.instance = 99;
  CAD_CHECK(m::broken_mates(odd, a.in.instances, 0, before, after) == Idx({2}));
}

CAD_TEST(the_line) {
  const Asm a = read("  mate concentric(base.m.bore, dowel.pin.side[1])\n"
                     "  mate coincident(spare.stock.top, lid.stock.bottom)\n");
  CAD_CHECK(m::impact_line(a.ma.mates[0], a.in.instances, "enclosure.asm") ==
            "breaks mate base\xE2\x86\x94" "dowel in enclosure.asm");
  CAD_CHECK(m::impact_line(a.ma.mates[1], a.in.instances, "sub/e.asm") ==
            "breaks mate spare\xE2\x86\x94lid in sub/e.asm");
  // An instance index past the end prints `?`, it is not read.
  m::MateRecord odd = a.ma.mates[0];
  odd.b.instance = 4;
  CAD_CHECK(m::impact_line(odd, a.in.instances, "e.asm") == "breaks mate base\xE2\x86\x94? in e.asm");
  odd.a.instance = 99;
  CAD_CHECK(m::impact_line(odd, a.in.instances, "") == "breaks mate ?\xE2\x86\x94? in ");
}
