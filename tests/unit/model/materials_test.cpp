// materials_test.cpp — acceptance tests for T-181: material_density and mass_grams in
// cad/model/materials.hpp, the nominal densities that turn a part's volume into its mass (SPEC §7.1's
// geometry level: "volume −945 mm³; mass −2.55 g").
//
// - every material of the table by its exact name, and in other ASCII case;
// - unknown names (empty, a near miss, extra spaces, a name with a trailing letter) give nothing;
// - mass_grams: mm³ times g/cm³ over 1000; SPEC §7.1's example with 6061-T6.
#include "cad/model/materials.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <optional>

namespace m = cad::model;

namespace {

bool density_is(const char* name, double want) {
  const std::optional<double> d = m::material_density(name);
  return d.has_value() && std::fabs(*d - want) <= 1e-12;
}

}  // namespace

CAD_TEST(table) {
  CAD_CHECK(density_is("6061-T6", 2.70));
  CAD_CHECK(density_is("7075-T6", 2.81));
  CAD_CHECK(density_is("2024-T3", 2.78));
  CAD_CHECK(density_is("5052-H32", 2.68));
  CAD_CHECK(density_is("304 stainless", 8.00));
  CAD_CHECK(density_is("316 stainless", 8.00));
  CAD_CHECK(density_is("1018 steel", 7.87));
  CAD_CHECK(density_is("4140 steel", 7.85));
  CAD_CHECK(density_is("C360 brass", 8.50));
  CAD_CHECK(density_is("Ti-6Al-4V", 4.43));
  CAD_CHECK(density_is("acetal", 1.41));
  CAD_CHECK(density_is("ABS", 1.05));
  CAD_CHECK(density_is("PEEK", 1.32));
  CAD_CHECK(density_is("nylon 6/6", 1.14));
  CAD_CHECK(m::kMaterials.size() == 14);
}

CAD_TEST(case_and_unknown) {
  CAD_CHECK(density_is("6061-t6", 2.70));
  CAD_CHECK(density_is("ti-6al-4v", 4.43));
  CAD_CHECK(density_is("abs", 1.05));
  CAD_CHECK(density_is("Acetal", 1.41));
  CAD_CHECK(density_is("NYLON 6/6", 1.14));
  CAD_CHECK(!m::material_density("").has_value());
  CAD_CHECK(!m::material_density("6061").has_value());
  CAD_CHECK(!m::material_density("6061-T6 ").has_value());
  CAD_CHECK(!m::material_density(" 6061-T6").has_value());
  CAD_CHECK(!m::material_density("6061-T6x").has_value());
  CAD_CHECK(!m::material_density("304").has_value());
  CAD_CHECK(!m::material_density("unobtainium").has_value());
}

CAD_TEST(mass) {
  CAD_CHECK(std::fabs(m::mass_grams(945.0, 2.70) - 2.5515) <= 1e-12);  // SPEC §7.1: -945 mm^3 -> -2.55 g
  CAD_CHECK(std::fabs(m::mass_grams(-945.0, 2.70) + 2.5515) <= 1e-12);
  CAD_CHECK(std::fabs(m::mass_grams(1000.0, 1.0) - 1.0) <= 1e-15);  // 1 cm^3 of water-dense material
  CAD_CHECK(std::fabs(m::mass_grams(109668.881, 2.70) - 296.1059787) <= 1e-9);
  CAD_CHECK(std::fabs(m::mass_grams(0.0, 8.0)) <= 0.0);
}
