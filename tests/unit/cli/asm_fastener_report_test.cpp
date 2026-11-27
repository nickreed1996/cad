// asm_fastener_report_test.cpp — acceptance tests for T-356: the text that reports an assembly's
// fastener checks (cad/cli/asm_fastener_report.hpp: fastener_text, fastener_fail_reason,
// fastener_line, fasteners_report; SPEC §6.5, D-037, D-045).
//
// - the statement as text; the reason of each failure; one `ok` / `FAIL` line with the
//   statement's place;
// - the report: failing fasteners only, or all of them; a count line with its singular and plural;
//   an assembly with no fastener reports nothing at all.
#include "cad/cli/asm_fastener_report.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_fastener_check.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace c = cad::cli;
namespace l = cad::lang;
namespace m = cad::model;
using E = m::FastenerCheckError;

namespace {

struct Asm {
  l::SyntaxTree t;
  m::InstancesResult in;
  m::FastenersResult fs;
};

Asm read(const std::string& fasteners) {
  Asm a;
  std::vector<l::Diagnostic> d;
  const std::string text =
      "assembly \"e\" {\n"                                    // 1
      "  use part box from \"box.part\"\n"                    // 2
      "  instance box \"base\" at(0, 0, 0)\n"                 // 3
      "  instance box \"lid\" at(0, 0, 20)\n" +               // 4
      fasteners + "}\n";
  CAD_REQUIRE(l::parse_file(l::tokenize(text), a.t, d));
  const m::UsesResult u = m::collect_uses(a.t, a.t.root);
  CAD_REQUIRE(u.error == m::UsesError::none);
  a.in = m::collect_instances(a.t, a.t.root, u.uses);
  CAD_REQUIRE(a.in.error == m::InstancesError::none);
  a.fs = m::collect_fasteners(a.t, a.t.root, a.in.instances);
  CAD_REQUIRE(a.fs.error == m::FastenersError::none);
  return a;
}

const char* kThree =
    "  fastener \"ISO 4762 M5x12\" \"s1\" into base.mount[1].bore\n"     // 5
    "    fastener \"ISO 7089 5\" \"w1\" into lid.stock.top\n"            // 6, indented more
    "  fastener \"DIN 912 M3x8\" \"s2\" into lid.m.bore\n";              // 7

}  // namespace

CAD_TEST(the_statement_as_text) {
  const Asm a = read(kThree);
  CAD_CHECK(c::fastener_text(a.fs.fasteners[0], a.in.instances) ==
            "fastener \"ISO 4762 M5x12\" \"s1\" into base.mount[1].bore");
  CAD_CHECK(c::fastener_text(a.fs.fasteners[1], a.in.instances) ==
            "fastener \"ISO 7089 5\" \"w1\" into lid.stock.top");
  // An instance index past the end prints `?`, it is not read.
  m::FastenerRecord odd = a.fs.fasteners[0];
  odd.instance = 2;
  CAD_CHECK(c::fastener_text(odd, a.in.instances) == "fastener \"ISO 4762 M5x12\" \"s1\" into ?.mount[1].bore");
}

CAD_TEST(reasons) {
  const Asm a = read(kThree);
  const m::FastenerRecord& f = a.fs.fasteners[2];
  CAD_CHECK(c::fastener_fail_reason(f, a.in.instances, E::none).empty());
  CAD_CHECK(c::fastener_fail_reason(f, a.in.instances, E::bad_instance) == "lid has no part");
  CAD_CHECK(c::fastener_fail_reason(f, a.in.instances, E::no_face) == "lid has no face m.bore");
  CAD_CHECK(c::fastener_fail_reason(f, a.in.instances, E::not_round) == "needs a round face");
  CAD_CHECK(c::fastener_fail_reason(f, a.in.instances, static_cast<E>(9)) == "fails");
  CAD_CHECK(c::fastener_fail_reason(a.fs.fasteners[0], a.in.instances, E::no_face) ==
            "base has no face mount[1].bore");
  m::FastenerRecord odd = f;
  odd.instance = 7;
  CAD_CHECK(c::fastener_fail_reason(odd, a.in.instances, E::bad_instance) == "? has no part");
}

CAD_TEST(one_line) {
  const Asm a = read(kThree);
  CAD_CHECK(c::fastener_line(a.t, "w/e.asm", a.fs.fasteners[0], a.in.instances, E::none) ==
            "ok   w/e.asm:5:3: fastener \"ISO 4762 M5x12\" \"s1\" into base.mount[1].bore\n");
  CAD_CHECK(c::fastener_line(a.t, "e.asm", a.fs.fasteners[1], a.in.instances, E::not_round) ==
            "FAIL e.asm:6:5: fastener \"ISO 7089 5\" \"w1\" into lid.stock.top: needs a round face\n");
  CAD_CHECK(c::fastener_line(a.t, "e.asm", a.fs.fasteners[2], a.in.instances, E::no_face) ==
            "FAIL e.asm:7:3: fastener \"DIN 912 M3x8\" \"s2\" into lid.m.bore: lid has no face m.bore\n");
}

CAD_TEST(the_report) {
  const Asm a = read(kThree);
  const std::string l5 = "ok   e.asm:5:3: fastener \"ISO 4762 M5x12\" \"s1\" into base.mount[1].bore\n";
  const std::string f6 = "FAIL e.asm:6:5: fastener \"ISO 7089 5\" \"w1\" into lid.stock.top: needs a round face\n";
  const std::string l7 = "ok   e.asm:7:3: fastener \"DIN 912 M3x8\" \"s2\" into lid.m.bore\n";
  const std::vector<E> mixed = {E::none, E::not_round, E::none};
  CAD_CHECK(c::fasteners_report(a.t, "e.asm", a.fs.fasteners, a.in.instances, mixed, false) ==
            f6 + "3 fasteners checked, 1 failed\n");
  CAD_CHECK(c::fasteners_report(a.t, "e.asm", a.fs.fasteners, a.in.instances, mixed, true) ==
            l5 + f6 + l7 + "3 fasteners checked, 1 failed\n");
  const std::vector<E> good = {E::none, E::none, E::none};
  CAD_CHECK(c::fasteners_report(a.t, "e.asm", a.fs.fasteners, a.in.instances, good, false) ==
            "3 fasteners checked, 0 failed\n");
  const std::vector<E> bad = {E::no_face, E::bad_instance, E::not_round};
  const std::string all_bad = c::fasteners_report(a.t, "e.asm", a.fs.fasteners, a.in.instances, bad, false);
  CAD_CHECK(all_bad == c::fasteners_report(a.t, "e.asm", a.fs.fasteners, a.in.instances, bad, true));
  CAD_CHECK(all_bad.ends_with("into lid.m.bore: needs a round face\n3 fasteners checked, 3 failed\n"));
  CAD_CHECK(all_bad.starts_with("FAIL e.asm:5:3: fastener \"ISO 4762 M5x12\" \"s1\" into base.mount[1].bore: base has "
                                "no face mount[1].bore\nFAIL e.asm:6:5: "));
}

CAD_TEST(one_and_none) {
  const Asm one = read("  fastener \"ISO 4762 M5x12\" \"s1\" into base.m.bore\n");
  const std::vector<E> ok = {E::none};
  const std::vector<E> no = {E::no_face};
  CAD_CHECK(c::fasteners_report(one.t, "e.asm", one.fs.fasteners, one.in.instances, ok, false) ==
            "1 fastener checked, 0 failed\n");
  CAD_CHECK(c::fasteners_report(one.t, "e.asm", one.fs.fasteners, one.in.instances, no, false) ==
            "FAIL e.asm:5:3: fastener \"ISO 4762 M5x12\" \"s1\" into base.m.bore: base has no face m.bore\n"
            "1 fastener checked, 1 failed\n");
  // No fastener statements: nothing, not even a count line, so an assembly without fasteners
  // reports exactly what it did before.
  const Asm none = read("");
  CAD_CHECK(c::fasteners_report(none.t, "e.asm", none.fs.fasteners, none.in.instances, {}, false).empty());
  CAD_CHECK(c::fasteners_report(none.t, "e.asm", none.fs.fasteners, none.in.instances, {}, true).empty());
}
