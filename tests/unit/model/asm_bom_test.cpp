// asm_bom_test.cpp — acceptance tests for T-327: bill_of_materials and bom_text in
// cad/model/asm_bom.hpp (SPEC §6.3: the bill of materials is derived from the source).
//
// - one line per used part that has an instance, in the order of the use statements, with its
//   instances in file order; a part with no instance has no line;
// - the text: a header, aligned columns, `-` for no revision, the instance names, a total line
//   with its singular and plural forms; the exact bytes.
#include "cad/model/asm_bom.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct Asm {
  l::SyntaxTree t;
  m::UsesResult u;
  m::InstancesResult in;
  bool ok = false;
};

Asm read(std::string_view body) {
  Asm a;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize("assembly \"a\" {\n" + std::string(body) + "}\n"), a.t, d)) return a;
  a.u = m::collect_uses(a.t, a.t.root);
  if (a.u.error != m::UsesError::none) return a;
  a.in = m::collect_instances(a.t, a.t.root, a.u.uses);
  a.ok = a.in.error == m::InstancesError::none;
  return a;
}

using Idx = std::vector<std::size_t>;

}  // namespace

CAD_TEST(lines_in_use_order) {
  const Asm a = read("  use part bracket from \"parts/bracket.part\" rev \"v1.2\"\n"
                     "  use part spare from \"spare.part\"\n"
                     "  use part lid from \"lid.part\"\n"
                     "  instance lid \"top\" at(0, 0, 40)\n"
                     "  instance bracket \"left\" at(0, 0, 0)\n"
                     "  instance bracket \"right\" at(200, 0, 0) rotate(Z, 180deg)\n"
                     "  instance bracket \"mid\" at(100, 0, 0)\n");
  CAD_REQUIRE(a.ok);
  const std::vector<m::BomLine> b = m::bill_of_materials(a.u.uses, a.in.instances);
  CAD_REQUIRE(b.size() == 2u);
  CAD_CHECK(b[0].use == 0u && b[0].instances == Idx({1, 2, 3}));
  CAD_CHECK(b[1].use == 2u && b[1].instances == Idx({0}));
  CAD_CHECK(m::bom_text(a.u.uses, a.in.instances) ==
            "qty  part     file                rev   instances\n"
            "3    bracket  parts/bracket.part  v1.2  left, right, mid\n"
            "1    lid      lid.part            -     top\n"
            "4 instances of 2 parts\n");
}

CAD_TEST(nothing_and_one) {
  {
    const Asm a = read("  use part lid from \"lid.part\"\n");
    CAD_REQUIRE(a.ok);
    CAD_CHECK(m::bill_of_materials(a.u.uses, a.in.instances).empty());
    CAD_CHECK(m::bom_text(a.u.uses, a.in.instances) == "qty  part  file  rev  instances\n0 instances of 0 parts\n");
    CAD_CHECK(m::bill_of_materials({}, {}).empty());
    CAD_CHECK(m::bom_text({}, {}) == "qty  part  file  rev  instances\n0 instances of 0 parts\n");
  }
  {
    const Asm a = read("  use part l from \"l.part\" rev \"a-long-revision\"\n  instance l \"i\" at(0, 0, 0)\n");
    CAD_REQUIRE(a.ok);
    CAD_CHECK(m::bom_text(a.u.uses, a.in.instances) ==
              "qty  part  file    rev              instances\n"
              "1    l     l.part  a-long-revision  i\n"
              "1 instance of 1 part\n");
  }
  {  // two instances of one part: plural instances, singular part
    const Asm a = read("  use part l from \"l.part\"\n  instance l \"i\" at(0, 0, 0)\n  instance l \"j\" at(1, 0, 0)\n");
    CAD_REQUIRE(a.ok);
    CAD_CHECK(m::bom_text(a.u.uses, a.in.instances) ==
              "qty  part  file    rev  instances\n"
              "2    l     l.part  -    i, j\n"
              "2 instances of 1 part\n");
  }
}

CAD_TEST(wide_columns) {
  std::string body = "  use part a_part_with_a_long_name from \"x.part\"\n  use part b from \"some/long/dir/b.part\"\n"
                     "  instance b \"only\" at(0, 0, 0)\n";
  for (int i = 0; i < 12; ++i) {
    body += "  instance a_part_with_a_long_name \"n" + std::to_string(i) + "\" at(" + std::to_string(i) + ", 0, 0)\n";
  }
  const Asm a = read(body);
  CAD_REQUIRE(a.ok);
  const std::vector<m::BomLine> b = m::bill_of_materials(a.u.uses, a.in.instances);
  CAD_REQUIRE(b.size() == 2u && b[0].instances.size() == 12u && b[0].instances[0] == 1u && b[0].instances[11] == 12u);
  CAD_CHECK(b[1].use == 1u && b[1].instances == Idx({0}));
  CAD_CHECK(m::bom_text(a.u.uses, a.in.instances) ==
            "qty  part                     file                  rev  instances\n"
            "12   a_part_with_a_long_name  x.part                -    n0, n1, n2, n3, n4, n5, n6, n7, n8, n9, n10, n11\n"
            "1    b                        some/long/dir/b.part  -    only\n"
            "13 instances of 2 parts\n");
}
