// asm_check_test.cpp — acceptance tests for T-341: checking an assembly's mates from its text
// (cad/cli/asm_check.hpp: run_asm_check, detail::mates_error_name; SPEC §6.2, D-034, D-036,
// D-037, D-038).
//
// - an assembly whose mates hold: status 0 and the count line; with `all`, every line;
// - mates that do not hold: status 1, their lines, the others left out;
// - each instance is checked with its own part and its own placement, units and params included;
// - what stops the check, status 2 and one error line, in the fixed order: parse, not an
//   assembly, use, instance, mate, placement, loading the parts;
// - the names of the mate reader's errors.
#include "cad/cli/asm_check.hpp"
#include "cad_test.hpp"

#include <string>
#include <utility>
#include <vector>

#include "cad/cli/asm_parts.hpp"
#include "cad/model/asm_mates.hpp"

namespace c = cad::cli;

namespace {

// A block 100 x 60 x 20 with a hole of diameter 6, 10 deep, down from the top at (50, 30).
const char* kBox =
    "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n"
    "    diameter 6\n    depth 10\n"
    "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
// A plain plate 40 x 30 x 5.
const char* kPlate = "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n";
// A pin of radius 3 about Z through the origin, 30 long.
const char* kPin =
    "part \"pin\" {\n  units mm\n  op revolve \"pin\" {\n    axis Z\n"
    "    profile polygon((0, 0), (3, 0), (3, 30), (0, 30))\n  }\n}\n";

struct Disk {
  std::vector<std::pair<std::string, std::string>> files = {
      {"w/box.part", kBox}, {"w/plate.part", kPlate}, {"w/parts/pin.part", kPin}};
  std::vector<std::string> asked;
  c::ReadFile reader() {
    return [this](const std::string& path, std::string& text) {
      asked.push_back(path);
      for (const auto& f : files) {
        if (f.first == path) {
          text = f.second;
          return true;
        }
      }
      return false;
    };
  }
};

const char* kUses =
    "assembly \"e\" {\n"                              // 1
    "  use part box from \"box.part\"\n"              // 2
    "  use part plate from \"plate.part\"\n"          // 3
    "  use part pin from \"parts/pin.part\"\n";       // 4

c::AsmCheckRun run(const std::string& rest, bool all = false) {
  Disk disk;
  return c::run_asm_check(std::string(kUses) + rest + "}\n", "w/e.asm", disk.reader(), all);
}

bool stops(const std::string& rest, const std::string& line) {
  const c::AsmCheckRun r = run(rest);
  return r.status == 2 && r.out.empty() && r.err == line;
}

const char* kGood =
    "  instance box \"base\" at(0, 0, 0)\n"                       // 5
    "  instance plate \"lid\" at(10, 10, 20)\n"                   // 6
    "  instance pin \"dowel\" at(50, 30, 0)\n"                    // 7
    "  mate coincident(base.stock.top, lid.stock.bottom)\n"       // 8
    "  mate concentric(base.m.bore, dowel.pin.side[1])\n";        // 9

}  // namespace

CAD_TEST(mates_that_hold) {
  const c::AsmCheckRun r = run(kGood);
  CAD_CHECK(r.status == 0 && r.err.empty() && r.out == "2 mates checked, 0 failed\n");
  const c::AsmCheckRun a = run(kGood, true);
  CAD_CHECK(a.status == 0 && a.err.empty() &&
            a.out == "ok   w/e.asm:8:3: coincident(base.stock.top, lid.stock.bottom)\n"
                     "ok   w/e.asm:9:3: concentric(base.m.bore, dowel.pin.side[1])\n"
                     "2 mates checked, 0 failed\n");
  // No mates at all is a pass; the parts are still loaded, each use once, from the assembly's folder.
  Disk disk;
  const c::AsmCheckRun n = c::run_asm_check(std::string(kUses) + "  instance box \"base\" at(0, 0, 0)\n}\n",
                                            "w/e.asm", disk.reader(), false);
  CAD_CHECK(n.status == 0 && n.out == "0 mates checked, 0 failed\n");
  CAD_CHECK(disk.asked == std::vector<std::string>({"w/box.part", "w/plate.part", "w/parts/pin.part"}));
}

CAD_TEST(mates_that_fail) {
  const std::string body =
      "  instance box \"base\" at(0, 0, 0)\n"                     // 5
      "  instance plate \"lid\" at(10, 10, 20.5)\n"               // 6
      "  instance pin \"dowel\" at(50.3, 30, 0)\n"                // 7
      "  mate coincident(base.stock.top, lid.stock.bottom)\n"     // 8
      "  mate concentric(base.m.bore, dowel.pin.side[1])\n"       // 9
      "  mate coincident(base.stock.bottom, dowel.pin.start)\n"   // 10: both at z = 0, both look down
      "  mate concentric(lid.m.bore, dowel.pin.side[1])\n"        // 11: the plate has no hole
      "  mate concentric(dowel.pin.side[1], base.m.bore)\n";      // 12
  const std::string f8 = "FAIL w/e.asm:8:3: coincident(base.stock.top, lid.stock.bottom): 0.5 mm apart\n";
  const std::string f9 = "FAIL w/e.asm:9:3: concentric(base.m.bore, dowel.pin.side[1]): 0.3 mm apart\n";
  const std::string f10 =
      "FAIL w/e.asm:10:3: coincident(base.stock.bottom, dowel.pin.start): the faces look the same way\n";
  const std::string f11 = "FAIL w/e.asm:11:3: concentric(lid.m.bore, dowel.pin.side[1]): lid has no face m.bore\n";
  const std::string f12 = "FAIL w/e.asm:12:3: concentric(dowel.pin.side[1], base.m.bore): 0.3 mm apart\n";
  const c::AsmCheckRun r = run(body);
  CAD_CHECK(r.status == 1 && r.err.empty());
  CAD_CHECK(r.out == f8 + f9 + f10 + f11 + f12 + "5 mates checked, 5 failed\n");

  // One failing among passing ones: only it is printed, unless all are asked for.
  const std::string mixed = std::string(kGood) + "  mate concentric(lid.m.bore, dowel.pin.side[1])\n";   // 10
  const std::string f = "FAIL w/e.asm:10:3: concentric(lid.m.bore, dowel.pin.side[1]): lid has no face m.bore\n";
  const c::AsmCheckRun m = run(mixed);
  CAD_CHECK(m.status == 1 && m.err.empty() && m.out == f + "3 mates checked, 1 failed\n");
  const c::AsmCheckRun ma = run(mixed, true);
  CAD_CHECK(ma.status == 1 &&
            ma.out == "ok   w/e.asm:8:3: coincident(base.stock.top, lid.stock.bottom)\n"
                      "ok   w/e.asm:9:3: concentric(base.m.bore, dowel.pin.side[1])\n" +
                          f + "3 mates checked, 1 failed\n");
}

CAD_TEST(each_instance_its_own_part_and_place) {
  // Two instances of one part, one of them turned; units and a param in the placement.
  const std::string body =
      "  units cm\n"                                                 // 5
      "  param h = 2\n"                                              // 6
      "  instance box \"base\" at(0, 0, 0)\n"                        // 7
      "  instance box \"upper\" at(10, 6, h) rotate(Z, 180deg)\n"    // 8: turned about Z, back over the base
      "  instance pin \"dowel\" at(5, 3, 1)\n"                       // 9
      "  mate coincident(base.stock.top, upper.stock.bottom)\n"      // 10
      "  mate concentric(base.m.bore, upper.m.bore)\n"               // 11
      "  mate concentric(upper.m.bore, dowel.pin.side[1])\n";        // 12
  const c::AsmCheckRun r = run(body, true);
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == "ok   w/e.asm:10:3: coincident(base.stock.top, upper.stock.bottom)\n"
                     "ok   w/e.asm:11:3: concentric(base.m.bore, upper.m.bore)\n"
                     "ok   w/e.asm:12:3: concentric(upper.m.bore, dowel.pin.side[1])\n"
                     "3 mates checked, 0 failed\n");
  // The same numbers read as millimetres do not fit.
  const c::AsmCheckRun mm = run(body.substr(body.find("  param")));
  CAD_CHECK(mm.status == 1);
}

CAD_TEST(what_stops_the_check) {
  Disk disk;
  const c::AsmCheckRun p = c::run_asm_check("assembly \"e\" {\n  use part\n", "w/e.asm", disk.reader(), false);
  CAD_CHECK(p.status == 2 && p.out.empty() && p.err.rfind("w/e.asm:", 0) == 0 && disk.asked.empty());

  const c::AsmCheckRun part = c::run_asm_check(std::string("\n ") + kPlate, "w/p.part", disk.reader(), false);
  CAD_CHECK(part.status == 2 && part.out.empty() && part.err == "w/p.part:2:2: error: not an assembly\n");

  const c::AsmCheckRun u =
      c::run_asm_check("assembly \"e\" {\n  use part box from \"box.step\"\n  instance nope \"a\" at(0, 0, 0)\n}\n",
                       "w/e.asm", disk.reader(), false);
  CAD_CHECK(u.status == 2 && u.out.empty() && u.err == "w/e.asm:2:3: error: use: bad_path\n");
  CAD_CHECK(disk.asked.empty());

  // An instance of a part that is not used; the mate after it is not looked at.
  CAD_CHECK(stops("  instance nope \"a\" at(0, 0, 0)\n  mate flush(a.x, b.y)\n",
                  "w/e.asm:5:3: error: instance: unknown_part\n"));
  // A mate that cannot be read, at the expression at fault; the placement after it is not looked at.
  CAD_CHECK(stops("  instance box \"base\" at(zz, 0, 0)\n  instance plate \"lid\" at(0, 0, 20)\n"
                  "  mate flush(base.stock.top, lid.stock.bottom)\n",
                  "w/e.asm:7:8: error: mate: unknown_kind\n"));
  CAD_CHECK(stops("  instance box \"base\" at(0, 0, 0)\n  mate concentric(base.m.bore, lid.m.bore)\n",
                  "w/e.asm:6:32: error: mate: unknown_instance\n"));
  CAD_CHECK(stops("  instance box \"base\" at(0, 0, 0)\n  mate concentric(base.m.bore)\n",
                  "w/e.asm:6:8: error: mate: bad_form\n"));
  // A placement that cannot be worked out: units, a param, an instance.
  CAD_CHECK(stops("  units deg\n  instance box \"base\" at(0, 0, 0)\n", "w/e.asm:5:3: error: units: not_length\n"));
  CAD_CHECK(stops("  param w = 2 * q\n  instance box \"base\" at(0, 0, 0)\n", "w/e.asm:5:17: error: param: eval\n"));
  CAD_CHECK(stops("  instance box \"base\" at(0, 0, 0) rotate(Z, 90)\n", "w/e.asm:5:45: error: instance: not_angle\n"));
}

CAD_TEST(parts_that_do_not_load) {
  // Placement is judged before any file is read.
  Disk early;
  const c::AsmCheckRun e = c::run_asm_check(std::string(kUses) + "  instance box \"base\" at(zz, 0, 0)\n}\n",
                                            "w/e.asm", early.reader(), false);
  CAD_CHECK(e.status == 2 && e.err == "w/e.asm:5:26: error: instance: eval\n" && early.asked.empty());

  Disk missing;
  missing.files.erase(missing.files.begin() + 1);
  const c::AsmCheckRun m = c::run_asm_check(std::string(kUses) + kGood + "}\n", "w/e.asm", missing.reader(), true);
  CAD_CHECK(m.status == 2 && m.out.empty() && m.err == "w/e.asm:3:3: error: use: cannot read 'w/plate.part'\n");

  Disk broken;
  broken.files[2].second = "part \"p\" {\n  units mm\n  param w = 2 * q\n}\n";
  const c::AsmCheckRun b = c::run_asm_check(std::string(kUses) + kGood + "}\n", "w/e.asm", broken.reader(), false);
  CAD_CHECK(b.status == 2 && b.out.empty() && b.err == "w/parts/pin.part:3:17: error: param: eval\n");
}

CAD_TEST(the_names) {
  using M = cad::model::MatesError;
  CAD_CHECK(c::detail::mates_error_name(M::none) == "none" && c::detail::mates_error_name(M::bad_form) == "bad_form");
  CAD_CHECK(c::detail::mates_error_name(M::unknown_kind) == "unknown_kind" &&
            c::detail::mates_error_name(M::bad_ref) == "bad_ref");
  CAD_CHECK(c::detail::mates_error_name(M::unknown_instance) == "unknown_instance" &&
            c::detail::mates_error_name(M::same_instance) == "same_instance");
  CAD_CHECK(c::detail::mates_error_name(static_cast<M>(6)) == "unknown" &&
            c::detail::mates_error_name(static_cast<M>(255)) == "unknown");
}
