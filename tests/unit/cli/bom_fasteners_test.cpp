// bom_fasteners_test.cpp — acceptance tests for T-335: fasteners in the bill of materials
// (cad/model/asm_bom.hpp: fastener_lines and the three-argument bom_text; cad/cli/bom_cmd.hpp:
// run_bom reads the fastener statements; SPEC §6.3, §6.5, D-035).
//
// - fastener_lines: one line per designation, in the order of first appearance, compared byte for
//   byte, with its fasteners in file order;
// - bom_text with fasteners: their rows after the parts' rows, in the same columns, and a second
//   total line with its singular and plural forms; with none, exactly the two-argument text;
// - run_bom: an assembly with fasteners; a bad fastener statement is the one error line, and is
//   reported after a bad instance;
// - the names of the fastener reader's errors.
#include "cad/cli/bom_cmd.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/model/asm_bom.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace c = cad::cli;
namespace m = cad::model;
using Idx = std::vector<std::size_t>;

namespace {

m::FastenerRecord fast(const char* designation, const char* name) {
  m::FastenerRecord r;
  r.designation = designation;
  r.name = name;
  return r;
}

const char* kHead =
    "assembly \"enclosure\" {\n"
    "  use part bracket from \"parts/bracket.part\" rev \"v1.2\"\n"
    "  use part lid from \"lid.part\"\n"
    "  instance bracket \"left\" at(0, 0, 0)\n"
    "  instance bracket \"right\" at(200, 0, 0) rotate(Z, 180deg)\n"
    "  instance lid \"top\" at(0, 0, 40)\n";

bool fails(const std::string& body, const std::string& line) {
  const c::BomRun r = c::run_bom(std::string(kHead) + body + "}\n", "e.asm");
  return r.status == 1 && r.out.empty() && r.err == line;
}

}  // namespace

CAD_TEST(lines_by_designation) {
  const std::vector<m::FastenerRecord> f = {fast("ISO 4762 M5x12", "a"), fast("ISO 7089 5", "w1"), fast("ISO 4762 M5x12", "b"),
                                            fast("ISO 4762 M5X12", "c"), fast("ISO 7089 5", "w2"), fast("ISO 4762 M5x12 ", "d"),
                                            fast("ISO 4762 M5x12", "e")};
  const std::vector<m::FastenerLine> l = m::fastener_lines(f);
  CAD_REQUIRE(l.size() == 4u);
  CAD_CHECK(l[0].designation == "ISO 4762 M5x12" && l[0].fasteners == Idx({0, 2, 6}));
  CAD_CHECK(l[1].designation == "ISO 7089 5" && l[1].fasteners == Idx({1, 4}));
  CAD_CHECK(l[2].designation == "ISO 4762 M5X12" && l[2].fasteners == Idx({3}));
  CAD_CHECK(l[3].designation == "ISO 4762 M5x12 " && l[3].fasteners == Idx({5}));
  CAD_CHECK(m::fastener_lines({}).empty());
}

CAD_TEST(the_text_with_fasteners) {
  std::vector<m::UseRecord> uses(2);
  uses[0].name = "bracket";
  uses[0].path = "b.part";
  uses[1].name = "lid";
  uses[1].path = "lid.part";
  uses[1].rev = "r7";
  uses[1].has_rev = true;
  std::vector<m::InstanceRecord> inst(2);
  inst[0].name = "left";
  inst[0].use = 0;
  inst[1].name = "top";
  inst[1].use = 1;
  {  // none: the two-argument text, byte for byte
    const std::string two = m::bom_text(uses, inst);
    CAD_CHECK(two == "qty  part     file      rev  instances\n"
                     "1    bracket  b.part    -    left\n"
                     "1    lid      lid.part  r7   top\n"
                     "2 instances of 2 parts\n");
    CAD_CHECK(m::bom_text(uses, inst, {}) == two);
  }
  {  // one fastener: singular twice; its designation widens the part column
    const std::vector<m::FastenerRecord> f = {fast("ISO 4762 M5x12", "screw")};
    CAD_CHECK(m::bom_text(uses, inst, f) == "qty  part            file      rev  instances\n"
                                            "1    bracket         b.part    -    left\n"
                                            "1    lid             lid.part  r7   top\n"
                                            "1    ISO 4762 M5x12  -         -    screw\n"
                                            "2 instances of 2 parts\n"
                                            "1 fastener of 1 kind\n");
  }
  {  // several of one kind: plural fasteners, singular kind
    const std::vector<m::FastenerRecord> f = {fast("M5", "s1"), fast("M5", "s2")};
    CAD_CHECK(m::bom_text(uses, inst, f) == "qty  part     file      rev  instances\n"
                                            "1    bracket  b.part    -    left\n"
                                            "1    lid      lid.part  r7   top\n"
                                            "2    M5       -         -    s1, s2\n"
                                            "2 instances of 2 parts\n"
                                            "2 fasteners of 1 kind\n");
  }
  {  // several kinds, twelve of one: the qty column widens; no parts at all
    std::vector<m::FastenerRecord> f;
    for (int i = 0; i < 12; ++i) f.push_back(fast("pin", "p"));
    f.push_back(fast("a nut", "n"));
    CAD_CHECK(m::bom_text({}, {}, f) == "qty  part   file  rev  instances\n"
                                        "12   pin    -     -    p, p, p, p, p, p, p, p, p, p, p, p\n"
                                        "1    a nut  -     -    n\n"
                                        "0 instances of 0 parts\n"
                                        "13 fasteners of 2 kinds\n");
  }
}

CAD_TEST(cad_bom_reads_fasteners) {
  const c::BomRun r = c::run_bom(std::string(kHead) +
                                     "  fastener \"ISO 4762 M5x12\" \"screw_1\" into left.mount[1].bore\n"
                                     "  fastener \"ISO 4762 M5x12\" \"screw_2\" into left.mount[2].bore\n"
                                     "  fastener \"ISO 7089 5\" \"washer_1\" into left.mount[1].bore\n"
                                     "  fastener \"ISO 4762 M5x12\" \"screw_3\" into right.mount[1].bore\n}\n",
                                 "e.asm");
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == "qty  part            file                rev   instances\n"
                     "2    bracket         parts/bracket.part  v1.2  left, right\n"
                     "1    lid             lid.part            -     top\n"
                     "3    ISO 4762 M5x12  -                   -     screw_1, screw_2, screw_3\n"
                     "1    ISO 7089 5      -                   -     washer_1\n"
                     "3 instances of 2 parts\n"
                     "4 fasteners of 2 kinds\n");
  // no fastener: as before
  const c::BomRun n = c::run_bom(std::string(kHead) + "}\n", "e.asm");
  CAD_CHECK(n.status == 0 && n.out == "qty  part     file                rev   instances\n"
                                      "2    bracket  parts/bracket.part  v1.2  left, right\n"
                                      "1    lid      lid.part            -     top\n"
                                      "3 instances of 2 parts\n");
  // a bad fastener statement, at that statement (line 8, after a good one on line 7)
  CAD_CHECK(fails("  fastener \"M5\" \"s\" into left.a\n    fastener \"M5\" \"t\" into nobody.a\n",
                  "e.asm:8:5: error: fastener: unknown_instance\n"));
  CAD_CHECK(fails("  fastener \"M5\" \"top\" into left.a\n", "e.asm:7:3: error: fastener: duplicate\n"));
  CAD_CHECK(fails("  fastener \" \" \"s\" into left.a\n", "e.asm:7:3: error: fastener: bad_designation\n"));
  // the instances are read before the fasteners
  CAD_CHECK(fails("  fastener \"M5\" \"s\" into\n  instance lid \"top\" at(0, 0, 0)\n", "e.asm:8:3: error: instance: duplicate\n"));
}

CAD_TEST(the_names_of_the_errors) {
  const char* const k[] = {"none", "bad_form", "bad_designation", "bad_name", "duplicate", "bad_ref", "unknown_instance"};
  for (std::uint8_t e = 0; e < 7; ++e)
    CAD_CHECK(c::detail::fasteners_error_name(static_cast<m::FastenersError>(e)) == k[e]);
  CAD_CHECK(c::detail::fasteners_error_name(static_cast<m::FastenersError>(7)) == "unknown" &&
            c::detail::fasteners_error_name(static_cast<m::FastenersError>(255)) == "unknown");
}
