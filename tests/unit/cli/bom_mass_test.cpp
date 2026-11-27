// bom_mass_test.cpp — acceptance tests for T-344: the bill of materials with each part's material
// and mass (cad/cli/bom_mass.hpp: PartMass, bom_mass_text; SPEC §6.3, D-040).
//
// - the seven columns, aligned over all rows; the mass of a row is the mass of one part times the
//   number of its instances;
// - `-` for a part with no material, for a part with no mass, and for both in a fastener's row;
// - the total line: the sum of the rows that have a mass and the number of rows that have none,
//   with its singular and plural forms;
// - masses belong to uses, not to rows: a use with no instance has no row and adds nothing.
#include "cad/cli/bom_mass.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "cad/model/asm_bom.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

m::UseRecord use(const char* name, const char* path, const char* rev = nullptr) {
  m::UseRecord u;
  u.name = name;
  u.path = path;
  if (rev != nullptr) {
    u.rev = rev;
    u.has_rev = true;
  }
  return u;
}

m::InstanceRecord inst(const char* name, std::size_t u) {
  m::InstanceRecord i;
  i.name = name;
  i.use = u;
  return i;
}

m::FastenerRecord fast(const char* designation, const char* name) {
  m::FastenerRecord f;
  f.designation = designation;
  f.name = name;
  return f;
}

}  // namespace

CAD_TEST(columns_and_row_masses) {
  const std::vector<m::UseRecord> uses = {use("bracket", "parts/bracket.part", "v1.2"), use("lid", "lid.part")};
  const std::vector<m::InstanceRecord> ins = {inst("top", 1), inst("left", 0), inst("right", 0)};
  const std::vector<c::PartMass> masses = {{"6061-T6", 148.0531}, {"ABS", 12.5}};
  CAD_CHECK(c::bom_mass_text(uses, ins, {}, masses) ==
            "qty  part     file                rev   material  mass       instances\n"
            "2    bracket  parts/bracket.part  v1.2  6061-T6   296.106 g  left, right\n"
            "1    lid      lid.part            -     ABS       12.5 g     top\n"
            "3 instances of 2 parts\n"
            "mass 308.606 g\n");
}

CAD_TEST(dashes_and_rows_without_a_mass) {
  const std::vector<m::UseRecord> uses = {use("a", "a.part"), use("b", "b.part"), use("c", "c.part")};
  const std::vector<m::InstanceRecord> ins = {inst("a1", 0), inst("b1", 1), inst("c1", 2), inst("c2", 2),
                                              inst("c3", 2)};
  // a: no material written; b: a material the table does not know; c: known.
  const std::vector<c::PartMass> masses = {{"", std::nullopt}, {"unobtainium", std::nullopt}, {"PEEK", 0.25}};
  CAD_CHECK(c::bom_mass_text(uses, ins, {}, masses) ==
            "qty  part  file    rev  material     mass    instances\n"
            "1    a     a.part  -    -            -       a1\n"
            "1    b     b.part  -    unobtainium  -       b1\n"
            "3    c     c.part  -    PEEK         0.75 g  c1, c2, c3\n"
            "5 instances of 3 parts\n"
            "mass 0.75 g, 2 rows without a mass\n");
  // One row without a mass: singular.
  const std::vector<c::PartMass> one = {{"ABS", 1.0}, {"x", std::nullopt}, {"PEEK", 0.25}};
  const std::string t = c::bom_mass_text(uses, ins, {}, one);
  CAD_CHECK(t.ends_with("5 instances of 3 parts\nmass 1.75 g, 1 row without a mass\n"));
  // A mass with no material name is still a mass: the two cells are independent.
  const std::vector<c::PartMass> odd = {{"", 2.0}, {"x", 3.0}, {"PEEK", 0.25}};
  CAD_CHECK(c::bom_mass_text(uses, ins, {}, odd) ==
            "qty  part  file    rev  material  mass    instances\n"
            "1    a     a.part  -    -         2 g     a1\n"
            "1    b     b.part  -    x         3 g     b1\n"
            "3    c     c.part  -    PEEK      0.75 g  c1, c2, c3\n"
            "5 instances of 3 parts\n"
            "mass 5.75 g\n");
}

CAD_TEST(fasteners_have_no_mass) {
  const std::vector<m::UseRecord> uses = {use("bracket", "b.part")};
  const std::vector<m::InstanceRecord> ins = {inst("left", 0)};
  const std::vector<m::FastenerRecord> fs = {fast("ISO 4762 M5x12", "s1"), fast("ISO 7089 5", "w1"),
                                             fast("ISO 4762 M5x12", "s2")};
  const std::vector<c::PartMass> masses = {{"1018 steel", 1000.0}};
  CAD_CHECK(c::bom_mass_text(uses, ins, fs, masses) ==
            "qty  part            file    rev  material    mass    instances\n"
            "1    bracket         b.part  -    1018 steel  1000 g  left\n"
            "2    ISO 4762 M5x12  -       -    -           -       s1, s2\n"
            "1    ISO 7089 5      -       -    -           -       w1\n"
            "1 instance of 1 part\n"
            "3 fasteners of 2 kinds\n"
            "mass 1000 g, 2 rows without a mass\n");
  // One fastener row and a part row without a mass: both counted.
  const std::vector<m::FastenerRecord> one = {fast("ISO 7089 5", "w1")};
  const std::vector<c::PartMass> none = {{"", std::nullopt}};
  CAD_CHECK(c::bom_mass_text(uses, ins, one, none) ==
            "qty  part        file    rev  material  mass  instances\n"
            "1    bracket     b.part  -    -         -     left\n"
            "1    ISO 7089 5  -       -    -         -     w1\n"
            "1 instance of 1 part\n"
            "1 fastener of 1 kind\n"
            "mass 0 g, 2 rows without a mass\n");
}

CAD_TEST(masses_belong_to_uses) {
  // The middle use has no instance: no row, and its mass is not part of anything. The row of the
  // third use takes masses[2], not masses[1].
  const std::vector<m::UseRecord> uses = {use("a", "a.part"), use("spare", "s.part"), use("c", "c.part")};
  const std::vector<m::InstanceRecord> ins = {inst("c1", 2), inst("a1", 0), inst("c2", 2)};
  const std::vector<c::PartMass> masses = {{"ABS", 10.0}, {"PEEK", 500.0}, {"acetal", 0.0005}};
  CAD_CHECK(c::bom_mass_text(uses, ins, {}, masses) ==
            "qty  part  file    rev  material  mass     instances\n"
            "1    a     a.part  -    ABS       10 g     a1\n"
            "2    c     c.part  -    acetal    0.001 g  c1, c2\n"
            "3 instances of 2 parts\n"
            "mass 10.001 g\n");
  // The total is the sum of the row masses before rounding, not of the printed cells.
  const std::vector<c::PartMass> small = {{"ABS", 0.0004}, {"PEEK", 500.0}, {"acetal", 0.0002}};
  CAD_CHECK(c::bom_mass_text(uses, ins, {}, small).ends_with("3 instances of 2 parts\nmass 0.001 g\n"));
  // Nothing at all.
  CAD_CHECK(c::bom_mass_text({}, {}, {}, {}) ==
            "qty  part  file  rev  material  mass  instances\n0 instances of 0 parts\nmass 0 g\n");
}
