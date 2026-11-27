// asm_check_fasteners_test.cpp — acceptance tests for T-357: `cad check FILE.asm` also checks the
// assembly's fasteners (cad/cli/asm_check.hpp: run_asm_check; SPEC §6.5, D-045).
//
// - fasteners that go into round faces: their count line after the mates';
// - a fastener into a missing or a flat face: status 1 and its line, like a failing mate;
// - an assembly with no fastener reports exactly what it did before;
// - a bad fastener statement stops the check (status 2) after the mates' own errors and before
//   any part file is read.
#include "cad/cli/asm_check.hpp"
#include "cad_test.hpp"

#include <string>
#include <utility>
#include <vector>

#include "cad/cli/asm_parts.hpp"

namespace c = cad::cli;

namespace {

// A block 100 x 60 x 20 with a hole of diameter 6, 10 deep, down from the top at (50, 30).
const char* kBox =
    "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n"
    "    diameter 6\n    depth 10\n"
    "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
const char* kPlate = "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n";

struct Disk {
  std::vector<std::string> asked;
  c::ReadFile reader() {
    return [this](const std::string& path, std::string& text) {
      asked.push_back(path);
      if (path == "w/box.part") {
        text = kBox;
        return true;
      }
      if (path == "w/plate.part") {
        text = kPlate;
        return true;
      }
      return false;
    };
  }
};

const char* kHead =
    "assembly \"e\" {\n"                                          // 1
    "  use part box from \"box.part\"\n"                          // 2
    "  use part plate from \"plate.part\"\n"                      // 3
    "  instance box \"base\" at(0, 0, 0)\n"                       // 4
    "  instance plate \"lid\" at(10, 10, 20)\n"                   // 5
    "  mate coincident(base.stock.top, lid.stock.bottom)\n";      // 6

c::AsmCheckRun run(const std::string& rest, bool all = false, std::vector<std::string>* asked = nullptr) {
  Disk disk;
  const c::AsmCheckRun r = c::run_asm_check(std::string(kHead) + rest + "}\n", "w/e.asm", disk.reader(), all);
  if (asked != nullptr) *asked = disk.asked;
  return r;
}

}  // namespace

CAD_TEST(fasteners_that_hold) {
  const std::string body = "  fastener \"ISO 4762 M5x12\" \"s1\" into base.m.bore\n"     // 7
                           "  fastener \"ISO 7089 5\" \"w1\" into base.m.bore\n";        // 8
  const c::AsmCheckRun r = run(body);
  CAD_CHECK(r.status == 0 && r.err.empty() &&
            r.out == "1 mate checked, 0 failed\n2 fasteners checked, 0 failed\n");
  const c::AsmCheckRun a = run(body, true);
  CAD_CHECK(a.status == 0 && a.err.empty() &&
            a.out == "ok   w/e.asm:6:3: coincident(base.stock.top, lid.stock.bottom)\n"
                     "1 mate checked, 0 failed\n"
                     "ok   w/e.asm:7:3: fastener \"ISO 4762 M5x12\" \"s1\" into base.m.bore\n"
                     "ok   w/e.asm:8:3: fastener \"ISO 7089 5\" \"w1\" into base.m.bore\n"
                     "2 fasteners checked, 0 failed\n");
}

CAD_TEST(fasteners_that_fail) {
  const std::string body = "  fastener \"ISO 4762 M5x12\" \"s1\" into base.m.bore\n"     // 7
                           "  fastener \"ISO 4762 M5x12\" \"s2\" into lid.m.bore\n"      // 8: the plate has no hole
                           "  fastener \"ISO 7089 5\" \"w1\" into base.stock.top\n";     // 9: flat
  const std::string f8 = "FAIL w/e.asm:8:3: fastener \"ISO 4762 M5x12\" \"s2\" into lid.m.bore: lid has no face m.bore\n";
  const std::string f9 = "FAIL w/e.asm:9:3: fastener \"ISO 7089 5\" \"w1\" into base.stock.top: needs a round face\n";
  const c::AsmCheckRun r = run(body);
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out == "1 mate checked, 0 failed\n" + f8 + f9 + "3 fasteners checked, 2 failed\n");
  // The mates all hold and one fastener fails: still status 1.
  const c::AsmCheckRun one = run("  fastener \"ISO 7089 5\" \"w1\" into base.m.floor\n");
  CAD_CHECK(one.status == 1 &&
            one.out == "1 mate checked, 0 failed\n"
                       "FAIL w/e.asm:7:3: fastener \"ISO 7089 5\" \"w1\" into base.m.floor: needs a round face\n"
                       "1 fastener checked, 1 failed\n");
  // A mate fails and the fasteners hold: status 1, both parts of the report.
  const c::AsmCheckRun mate = run("  mate coincident(base.stock.bottom, lid.stock.bottom)\n"            // 7
                                  "  fastener \"ISO 4762 M5x12\" \"s1\" into base.m.bore\n");          // 8
  CAD_CHECK(mate.status == 1 &&
            mate.out == "FAIL w/e.asm:7:3: coincident(base.stock.bottom, lid.stock.bottom): 20 mm apart\n"
                        "2 mates checked, 1 failed\n1 fastener checked, 0 failed\n");
}

CAD_TEST(no_fasteners_nothing_changes) {
  const c::AsmCheckRun r = run("");
  CAD_CHECK(r.status == 0 && r.err.empty() && r.out == "1 mate checked, 0 failed\n");
  const c::AsmCheckRun a = run("", true);
  CAD_CHECK(a.out == "ok   w/e.asm:6:3: coincident(base.stock.top, lid.stock.bottom)\n1 mate checked, 0 failed\n");
}

CAD_TEST(a_bad_fastener_statement_stops_the_check) {
  std::vector<std::string> asked;
  const c::AsmCheckRun r = run("  fastener \"ISO 4762 M5x12\" \"s1\" into nobody.m.bore\n", false, &asked);
  CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "w/e.asm:7:3: error: fastener: unknown_instance\n");
  CAD_CHECK(asked.empty());
  const c::AsmCheckRun dup = run("  fastener \"a\" \"s1\" into base.m.bore\n"
                                 "  fastener \"a\" \"s1\" into base.m.bore\n",
                                 false, &asked);
  CAD_CHECK(dup.status == 2 && dup.out.empty() && dup.err == "w/e.asm:8:3: error: fastener: duplicate\n");
  CAD_CHECK(asked.empty());
  // A bad mate is reported before a bad fastener above it; a bad placement after it.
  const c::AsmCheckRun m = run("  fastener \"a\" \"s1\" into nobody.x\n  mate glued(base.a, lid.b)\n");
  CAD_CHECK(m.status == 2 && m.err.starts_with("w/e.asm:8:") && m.err.ends_with(": error: mate: unknown_kind\n"));
  const c::AsmCheckRun p = run("  instance plate \"far\" at(1, 2, nothing)\n"
                               "  fastener \"a\" \"s1\" into nobody.x\n");
  CAD_CHECK(p.status == 2 && p.err == "w/e.asm:8:3: error: fastener: unknown_instance\n");
}
