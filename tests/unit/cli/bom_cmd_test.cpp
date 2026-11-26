// bom_cmd_test.cpp — acceptance tests for T-328: run_bom in cad/cli/bom_cmd.hpp, the decisions of
// `cad bom` (SPEC §6.3: the bill of materials derived from the assembly's source).
//
// - an assembly's bill: the exact text, status 0, no error text; the same on a second run;
// - failures, status 1 and one line `file:line:column: error: ...`, nothing on out: a parse
//   error, a file that is not an assembly, a bad use statement, a bad instance statement; a bad
//   use is reported before a bad instance above it;
// - the names of the two readers' errors, every value.
#include "cad/cli/bom_cmd.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>

#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

const char* kAsm =
    "assembly \"enclosure\" {\n"
    "  use part bracket from \"parts/bracket.part\" rev \"v1.2\"\n"
    "  use part lid from \"lid.part\"\n"
    "  use part spare from \"spare.part\"\n"
    "\n"
    "  instance lid \"top\" at(0, 0, 40)\n"
    "  instance bracket \"left\" at(0, 0, 0)\n"
    "  instance bracket \"right\" at(200, 0, 0) rotate(Z, 180deg)\n"
    "}\n";

bool fails(const std::string& src, const std::string& line) {
  const c::BomRun r = c::run_bom(src, "dir/e.asm");
  return r.status == 1 && r.out.empty() && r.err == line;
}

}  // namespace

CAD_TEST(the_bill) {
  const c::BomRun r = c::run_bom(kAsm, "enclosure.asm");
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == "qty  part     file                rev   instances\n"
                     "2    bracket  parts/bracket.part  v1.2  left, right\n"
                     "1    lid      lid.part            -     top\n"
                     "3 instances of 2 parts\n");
  const c::BomRun again = c::run_bom(kAsm, "enclosure.asm");
  CAD_CHECK(again.status == 0 && again.out == r.out && again.err.empty());
  const c::BomRun empty = c::run_bom("assembly \"e\" {\n}\n", "e.asm");
  CAD_CHECK(empty.status == 0 && empty.err.empty() &&
            empty.out == "qty  part  file  rev  instances\n0 instances of 0 parts\n");
}

CAD_TEST(failures) {
  {  // a parse error: the parser's own line
    const c::BomRun r = c::run_bom("assembly \"e\" {\n  use part ( \n}\n", "dir/e.asm");
    CAD_CHECK(r.status == 1 && r.out.empty() && r.err.starts_with("dir/e.asm:") &&
              r.err.find(": error: ") != std::string::npos && r.err.ends_with("\n"));
  }
  CAD_CHECK(fails("part \"p\" {\n  units mm\n}\n",
                  "dir/e.asm:1:1: error: not an assembly: cad bom lists the parts of `assembly` files\n"));
  CAD_CHECK(fails("\n  Assembly \"p\" {\n}\n",
                  "dir/e.asm:2:3: error: not an assembly: cad bom lists the parts of `assembly` files\n"));
  CAD_CHECK(fails("assembly \"e\" {\n  use part a from \"a.part\"\n\n    use part b from \"b.step\"\n}\n",
                  "dir/e.asm:4:5: error: use: bad_path\n"));
  CAD_CHECK(fails("assembly \"e\" {\n  use part a from \"a.part\"; use part a from \"b.part\"\n}\n",
                  "dir/e.asm:2:29: error: use: duplicate\n"));
  CAD_CHECK(fails("assembly \"e\" {\n  use part a from \"a.part\"\n  instance a \"i\" at(0, 0, 0)\n  instance b \"j\" at(0, 0, 0)\n}\n",
                  "dir/e.asm:4:3: error: instance: unknown_part\n"));
  CAD_CHECK(fails("assembly \"e\" {\n  use part a from \"a.part\"\n  instance a \"i\" at(0, 0, 0) rotate(z, 1deg)\n}\n",
                  "dir/e.asm:3:3: error: instance: bad_rotate\n"));
  // the uses are read first: a bad use below a bad instance is the one reported
  CAD_CHECK(fails("assembly \"e\" {\n  instance a \"i\" at(0)\n  use part A from \"a.part\"\n}\n",
                  "dir/e.asm:3:3: error: use: bad_name\n"));
}

CAD_TEST(the_names_of_the_errors) {
  const char* const u[] = {"none", "bad_form", "bad_name", "duplicate", "bad_path", "bad_rev"};
  for (std::uint8_t e = 0; e < 6; ++e) CAD_CHECK(c::detail::uses_error_name(static_cast<m::UsesError>(e)) == u[e]);
  CAD_CHECK(c::detail::uses_error_name(static_cast<m::UsesError>(6)) == "unknown" &&
            c::detail::uses_error_name(static_cast<m::UsesError>(255)) == "unknown");
  const char* const i[] = {"none", "bad_form", "unknown_part", "bad_name", "duplicate", "bad_at", "bad_rotate"};
  for (std::uint8_t e = 0; e < 7; ++e)
    CAD_CHECK(c::detail::instances_error_name(static_cast<m::InstancesError>(e)) == i[e]);
  CAD_CHECK(c::detail::instances_error_name(static_cast<m::InstancesError>(7)) == "unknown" &&
            c::detail::instances_error_name(static_cast<m::InstancesError>(255)) == "unknown");
}
