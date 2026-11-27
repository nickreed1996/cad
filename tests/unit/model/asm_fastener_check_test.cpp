// asm_fastener_check_test.cpp — acceptance tests for T-355: one fastener checked against the part
// it goes into (cad/model/asm_fastener_check.hpp: check_fastener, fastener_reason; SPEC §6.5,
// D-035, D-045).
//
// - a fastener into a bore (a cylinder) or a countersink (a cone) is fine;
// - into a face the part does not have: no_face; into a flat face: not_round;
// - an instance with no part, or an index past the end: bad_instance, judged first;
// - the face is looked up in the fastener's own instance, among live faces, by its whole name;
// - the reason texts and the enum values.
#include "cad/model/asm_fastener_check.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_mate_check.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_ops.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::FastenerCheckError;

namespace {

m::PartState build(const std::string& src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == m::BuildError::none);
  return r.state;
}

// A block 100 x 60 x 20 with one hole "m" at (50, 30): `lines` are the hole's type statements.
m::PartState holed(const std::string& lines) {
  return build("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
               "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n" + lines +
               "    depth 10\n    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n");
}

m::FastenerRecord into(std::size_t instance, const char* face) {
  m::FastenerRecord f;
  f.designation = "ISO 4762 M5x12";
  f.name = "s";
  f.instance = instance;
  f.face = face;
  return f;
}

m::PlacedPart placed(const m::PartState& s) {
  m::PlacedPart p;
  p.body = &s.body;
  p.names = s.names;
  return p;
}

}  // namespace

CAD_TEST(round_faces_hold_a_fastener) {
  const m::PartState drilled = holed("    type drilled\n    diameter 5.5\n");
  const m::PartState sunk = holed("    type countersunk\n    diameter 5.5\n    countersink_diameter 10.4\n");
  const std::vector<m::PlacedPart> parts = {placed(drilled), placed(sunk)};
  CAD_CHECK(m::check_fastener(into(0, "m.bore"), parts) == E::none);
  CAD_CHECK(m::check_fastener(into(1, "m.bore"), parts) == E::none);
  CAD_CHECK(m::check_fastener(into(1, "m.countersink"), parts) == E::none);   // a cone
}

CAD_TEST(a_missing_or_flat_face) {
  const m::PartState drilled = holed("    type drilled\n    diameter 5.5\n");
  const m::PartState sunk = holed("    type countersunk\n    diameter 5.5\n    countersink_diameter 10.4\n");
  const std::vector<m::PlacedPart> parts = {placed(drilled), placed(sunk)};
  CAD_CHECK(m::check_fastener(into(0, "m.floor"), parts) == E::not_round);
  CAD_CHECK(m::check_fastener(into(0, "stock.top"), parts) == E::not_round);
  CAD_CHECK(m::check_fastener(into(0, "q.bore"), parts) == E::no_face);
  // The face is looked up in the fastener's own instance: only the second part has a countersink.
  CAD_CHECK(m::check_fastener(into(0, "m.countersink"), parts) == E::no_face);
  // The whole name, exactly.
  CAD_CHECK(m::check_fastener(into(0, "m.bor"), parts) == E::no_face);
  CAD_CHECK(m::check_fastener(into(0, "m.bore "), parts) == E::no_face);
  CAD_CHECK(m::check_fastener(into(0, "M.bore"), parts) == E::no_face);
  CAD_CHECK(m::check_fastener(into(0, ""), parts) == E::no_face);
}

CAD_TEST(an_instance_with_no_part) {
  const m::PartState drilled = holed("    type drilled\n    diameter 5.5\n");
  const std::vector<m::PlacedPart> parts = {placed(drilled), m::PlacedPart{}};
  CAD_CHECK(m::check_fastener(into(1, "m.bore"), parts) == E::bad_instance);
  CAD_CHECK(m::check_fastener(into(2, "m.bore"), parts) == E::bad_instance);
  CAD_CHECK(m::check_fastener(into(99, "nothing"), parts) == E::bad_instance);
  CAD_CHECK(m::check_fastener(into(0, "m.bore"), {}) == E::bad_instance);
}

CAD_TEST(only_live_faces_within_both_arrays) {
  m::PartState s = holed("    type drilled\n    diameter 5.5\n");
  std::size_t bore = s.names.size();
  for (std::size_t i = 0; i < s.names.size(); ++i) {
    if (s.names[i] == "m.bore") bore = i;
  }
  CAD_REQUIRE(bore < s.names.size() && bore < s.body.faces.size());
  // A dead face does not count, even with the right name.
  m::PartState dead = s;
  dead.body.faces[bore].alive = false;
  CAD_CHECK(m::check_fastener(into(0, "m.bore"), std::vector<m::PlacedPart>{placed(dead)}) == E::no_face);
  // A second live face of the same name: the lowest index is the one judged.
  m::PartState twice = s;
  std::size_t flat = s.names.size();
  for (std::size_t i = 0; i < s.names.size(); ++i) {
    if (s.names[i] == "stock.top") flat = i;
  }
  CAD_REQUIRE(flat < s.names.size());
  twice.names[flat] = "m.bore";
  const E got = m::check_fastener(into(0, "m.bore"), std::vector<m::PlacedPart>{placed(twice)});
  CAD_CHECK(got == (flat < bore ? E::not_round : E::none));
  // More names than faces: the names past the faces are not looked at.
  m::PartState extra = s;
  extra.names.push_back("ghost");
  CAD_CHECK(m::check_fastener(into(0, "ghost"), std::vector<m::PlacedPart>{placed(extra)}) == E::no_face);
  // Fewer names than faces: the faces past the names have no name.
  m::PartState fewer = s;
  fewer.names.resize(bore);
  CAD_CHECK(m::check_fastener(into(0, "m.bore"), std::vector<m::PlacedPart>{placed(fewer)}) == E::no_face);
}

CAD_TEST(reasons_and_values) {
  CAD_CHECK(m::fastener_reason(E::none).empty());
  CAD_CHECK(m::fastener_reason(E::bad_instance) == "the instance has no part");
  CAD_CHECK(m::fastener_reason(E::no_face) == "no such face");
  CAD_CHECK(m::fastener_reason(E::not_round) == "not a round face");
  CAD_CHECK(m::fastener_reason(static_cast<E>(4)) == "unknown");
  CAD_CHECK(m::fastener_reason(static_cast<E>(255)) == "unknown");
  CAD_CHECK(static_cast<std::uint8_t>(E::none) == 0 && static_cast<std::uint8_t>(E::bad_instance) == 1 &&
            static_cast<std::uint8_t>(E::no_face) == 2 && static_cast<std::uint8_t>(E::not_round) == 3);
}
