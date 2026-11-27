// asm_part_mass_test.cpp — acceptance tests for T-342: the material, volume and mass of a part an
// assembly uses (cad/cli/asm_parts.hpp: UsedPart::material, part_volume, part_mass_grams;
// SPEC §6.3).
//
// - load_used_parts keeps each part's material as its file writes it, empty when it writes none;
// - part_volume: the volume `cad build` and `cad diff` print, of the part's mesh;
// - part_mass_grams: that volume at the density of the material, and nothing when the material
//   is not written or not in the table.
#include "cad/cli/asm_parts.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "cad/cli/check_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_uses.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

// A block x by 10 by 10, with `extra` among the part's statements.
std::string block(const char* x, const std::string& extra) {
  return std::string("part \"p\" {\n  units mm\n") + extra + "  process mill_3axis { stock block(" + x +
         ", 10, 10) }\n}\n";
}

c::UsedParts load(const std::vector<std::pair<std::string, std::string>>& files) {
  std::string text = "assembly \"e\" {\n";
  for (std::size_t i = 0; i < files.size(); ++i)
    text += "  use part p" + std::to_string(i) + " from \"" + files[i].first + "\"\n";
  text += "}\n";
  cad::lang::SyntaxTree tree;
  std::string err;
  CAD_REQUIRE(c::detail::parse_text(text, "e.asm", tree, err));
  const m::UsesResult u = m::collect_uses(tree, tree.root);
  CAD_REQUIRE(u.error == m::UsesError::none);
  return c::load_used_parts(tree, "e.asm", u.uses, [&files](const std::string& path, std::string& out) {
    for (const auto& f : files) {
      if (f.first == path) {
        out = f.second;
        return true;
      }
    }
    return false;
  });
}

bool near(std::optional<double> a, double b) { return a.has_value() && std::fabs(*a - b) < 1e-9; }

}  // namespace

CAD_TEST(the_material_is_kept_as_written) {
  const c::UsedParts r = load({{"a.part", block("10", "  material \"6061-T6\"\n")},
                               {"b.part", block("20", "")},
                               {"c.part", block("30", "  material \"Unobtainium\"\n")},
                               {"d.part", block("40", "  material \"304\"\n")}});
  CAD_REQUIRE(r.status == 0 && r.parts.size() == 4u);
  CAD_CHECK(r.parts[0].material == "6061-T6");
  CAD_CHECK(r.parts[1].material.empty());
  CAD_CHECK(r.parts[2].material == "Unobtainium");
  CAD_CHECK(r.parts[3].material == "304");
  CAD_CHECK(c::UsedPart{}.material.empty());
}

CAD_TEST(volume_and_mass) {
  const c::UsedParts r = load({{"a.part", block("10", "  material \"6061-T6\"\n")},
                               {"b.part", block("20", "")},
                               {"c.part", block("30", "  material \"Unobtainium\"\n")},
                               {"d.part", block("40", "  material \"6061-t6\"\n")}});
  CAD_REQUIRE(r.status == 0 && r.parts.size() == 4u);
  // A block's mesh is exact: x * 10 * 10 mm^3.
  CAD_CHECK(near(c::part_volume(r.parts[0]), 1000.0));
  CAD_CHECK(near(c::part_volume(r.parts[1]), 2000.0));
  CAD_CHECK(near(c::part_volume(r.parts[2]), 3000.0));
  // 6061-T6 is 2.70 g/cm^3: 1000 mm^3 is 2.7 g. The table ignores case.
  CAD_CHECK(near(c::part_mass_grams(r.parts[0]), 2.7));
  CAD_CHECK(near(c::part_mass_grams(r.parts[3]), 10.8));
  // No material, or one the table does not know: no mass, but still a volume.
  CAD_CHECK(!c::part_mass_grams(r.parts[1]).has_value());
  CAD_CHECK(!c::part_mass_grams(r.parts[2]).has_value());

  // The functions read the part they are given, nothing remembered from the load.
  c::UsedPart p = r.parts[1];
  p.material = "7075-T6";
  CAD_CHECK(near(c::part_mass_grams(p), 2000.0 * 2.81 / 1000.0));
}

CAD_TEST(a_part_with_nothing_built) {
  // No body: the mesh is empty and its volume 0; with a known material the mass is 0, not missing.
  c::UsedPart p;
  const std::optional<double> v = c::part_volume(p);
  if (v.has_value()) {
    CAD_CHECK(*v == 0.0);
    p.material = "6061-T6";
    CAD_CHECK(near(c::part_mass_grams(p), 0.0));
  } else {
    p.material = "6061-T6";
    CAD_CHECK(!c::part_mass_grams(p).has_value());
  }
}

CAD_TEST(a_round_part) {
  // A pin of radius 3, 30 long: the mesh replaces the circle with chords, so the volume is a
  // little under pi * 9 * 30 = 848.23 and is the number `cad build` prints for the part.
  const c::UsedParts r = load({{"pin.part",
                                "part \"s\" {\n  units mm\n  material \"1018 steel\"\n  op revolve \"pin\" {\n    axis Z\n"
                                "    profile polygon((0, 0), (3, 0), (3, 30), (0, 30))\n  }\n}\n"}});
  CAD_REQUIRE(r.status == 0 && r.parts.size() == 1u);
  const std::optional<double> v = c::part_volume(r.parts[0]);
  CAD_REQUIRE(v.has_value());
  CAD_CHECK(*v > 800.0 && *v < 848.24);
  const std::optional<double> g = c::part_mass_grams(r.parts[0]);
  CAD_REQUIRE(g.has_value());
  CAD_CHECK(std::fabs(*g - *v * 7.87 / 1000.0) < 1e-9);
}
