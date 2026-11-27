// bom_mass_cmd_test.cpp — acceptance tests for T-346: run_bom with a reader, the bill of materials
// with each part's material and mass taken from the part files (cad/cli/bom_cmd.hpp; SPEC §6.3,
// D-040).
//
// - with a reader: the bill with the material and mass columns, the masses the parts' meshes and
//   materials give; every use is read once, from the assembly's folder, in the order of the uses;
// - a part with no material or an unknown one still gets its row, with `-` for the mass;
// - without a reader (the two-argument form or a null pointer): the plain bill, no file opened;
// - the assembly's own errors come before any file is read; a part that cannot be read or built
//   ends the run with status 1 and load_used_parts' line.
#include "cad/cli/bom_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <utility>
#include <vector>

#include "cad/cli/asm_parts.hpp"

namespace c = cad::cli;

namespace {

// A block x by 10 by 10 with `extra` among its statements.
std::string block(const char* x, const std::string& extra) {
  return std::string("part \"p\" {\n  units mm\n") + extra + "  process mill_3axis { stock block(" + x +
         ", 10, 10) }\n}\n";
}

struct Disk {
  std::vector<std::pair<std::string, std::string>> files = {
      {"w/steel.part", block("100", "  material \"1018 steel\"\n")},   // 10000 mm^3 at 7.87: 78.7 g
      {"w/parts/abs.part", block("20", "  material \"ABS\"\n")},       // 2000 mm^3
      {"w/bare.part", block("30", "")},
      {"w/odd.part", block("40", "  material \"unobtainium\"\n")},
      {"w/broken.part", "part \"b\" {\n"}};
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

const char* kAsm =
    "assembly \"e\" {\n"                                       // 1
    "  use part steel from \"steel.part\" rev \"v2\"\n"        // 2
    "  use part abs from \"parts/abs.part\"\n"                 // 3
    "  use part bare from \"bare.part\"\n"                     // 4
    "  use part odd from \"odd.part\"\n"                       // 5
    "  instance abs \"cover\" at(0, 0, 0)\n"                   // 6
    "  instance steel \"left\" at(0, 0, 0)\n"                  // 7
    "  instance steel \"right\" at(200, 0, 0)\n"               // 8
    "  instance bare \"shim\" at(0, 0, 0)\n"                   // 9
    "  instance odd \"thing\" at(0, 0, 0)\n"                   // 10
    "  fastener \"ISO 4762 M5x12\" \"s1\" into left.stock.top\n" // 11
    "}\n";

}  // namespace

CAD_TEST(the_bill_with_masses) {
  Disk disk;
  const c::ReadFile read = disk.reader();
  const c::BomRun r = c::run_bom(kAsm, "w/e.asm", &read);
  CAD_CHECK(r.status == 0 && r.err.empty());
  // ABS is 1.05 g/cm^3 in the table: 2000 mm^3 is 2.1 g.
  CAD_CHECK(r.out ==
            "qty  part            file            rev  material     mass     instances\n"
            "2    steel           steel.part      v2   1018 steel   157.4 g  left, right\n"
            "1    abs             parts/abs.part  -    ABS          2.1 g    cover\n"
            "1    bare            bare.part       -    -            -        shim\n"
            "1    odd             odd.part        -    unobtainium  -        thing\n"
            "1    ISO 4762 M5x12  -               -    -            -        s1\n"
            "5 instances of 4 parts\n"
            "1 fastener of 1 kind\n"
            "mass 159.5 g, 3 rows without a mass\n");
  CAD_CHECK(disk.asked ==
            std::vector<std::string>({"w/steel.part", "w/parts/abs.part", "w/bare.part", "w/odd.part"}));
}

CAD_TEST(without_a_reader_the_plain_bill) {
  const std::string plain =
      "qty  part            file            rev  instances\n"
      "2    steel           steel.part      v2   left, right\n"
      "1    abs             parts/abs.part  -    cover\n"
      "1    bare            bare.part       -    shim\n"
      "1    odd             odd.part        -    thing\n"
      "1    ISO 4762 M5x12  -               -    s1\n"
      "5 instances of 4 parts\n"
      "1 fastener of 1 kind\n";
  const c::BomRun two = c::run_bom(kAsm, "w/e.asm");
  CAD_CHECK(two.status == 0 && two.err.empty() && two.out == plain);
  const c::BomRun null = c::run_bom(kAsm, "w/e.asm", nullptr);
  CAD_CHECK(null.status == 0 && null.err.empty() && null.out == plain);
}

CAD_TEST(every_use_is_loaded) {
  // A use with no instance has no row, but its file is still read: a use of a file that is not there
  // is a mistake in the assembly either way.
  Disk disk;
  const c::ReadFile read = disk.reader();
  const std::string text = "assembly \"e\" {\n  use part abs from \"parts/abs.part\"\n"
                           "  use part gone from \"gone.part\"\n  instance abs \"a\" at(0, 0, 0)\n}\n";
  const c::BomRun r = c::run_bom(text, "w/e.asm", &read);
  CAD_CHECK(r.status == 1 && r.out.empty() && r.err == "w/e.asm:3:3: error: use: cannot read 'w/gone.part'\n");
  // With the file there: no row for it, and its mass is in no total.
  const std::string ok = "assembly \"e\" {\n  use part abs from \"parts/abs.part\"\n"
                         "  use part steel from \"steel.part\"\n  instance abs \"a\" at(0, 0, 0)\n}\n";
  const c::BomRun g = c::run_bom(ok, "w/e.asm", &read);
  CAD_CHECK(g.status == 0 && g.err.empty() &&
            g.out == "qty  part  file            rev  material  mass   instances\n"
                     "1    abs   parts/abs.part  -    ABS       2.1 g  a\n"
                     "1 instance of 1 part\n"
                     "mass 2.1 g\n");
}

CAD_TEST(failures) {
  Disk disk;
  const c::ReadFile read = disk.reader();
  // The assembly's own errors: before any file is read.
  const c::BomRun bad = c::run_bom("assembly \"e\" {\n  use part steel from \"steel.part\"\n"
                                   "  instance nope \"a\" at(0, 0, 0)\n}\n",
                                   "w/e.asm", &read);
  CAD_CHECK(bad.status == 1 && bad.out.empty() && bad.err == "w/e.asm:3:3: error: instance: unknown_part\n");
  const c::BomRun fast = c::run_bom("assembly \"e\" {\n  use part steel from \"steel.part\"\n"
                                    "  instance steel \"a\" at(0, 0, 0)\n"
                                    "  fastener \"M5\" \"s\" into b.stock.top\n}\n",
                                    "w/e.asm", &read);
  CAD_CHECK(fast.status == 1 && fast.out.empty() &&
            fast.err == "w/e.asm:4:3: error: fastener: unknown_instance\n");
  const c::BomRun part = c::run_bom("part \"p\" {\n  units mm\n}\n", "w/p.part", &read);
  CAD_CHECK(part.status == 1 && part.err == "w/p.part:1:1: error: not an assembly: cad bom lists the parts of "
                                            "`assembly` files\n");
  CAD_CHECK(disk.asked.empty());
  // A part file that does not parse: its own line, in its own file.
  const c::BomRun broken = c::run_bom("assembly \"e\" {\n  use part steel from \"steel.part\"\n"
                                      "  use part b from \"broken.part\"\n  use part abs from \"parts/abs.part\"\n}\n",
                                      "w/e.asm", &read);
  CAD_CHECK(broken.status == 1 && broken.out.empty() && broken.err == "w/broken.part:2:1: error: expected '}'\n");
  CAD_CHECK(disk.asked == std::vector<std::string>({"w/steel.part", "w/broken.part"}));
}
