// Nominal densities of the stock materials a part file names ("material "6061-T6"", SPEC §0) and
// the mass of a volume: the "mass -2.55 g" of the geometry diff (SPEC §7.1), and a BOM later.
//
// The numbers are nominal room-temperature handbook densities in g/cm³, given to two decimals:
// enough for a mass in a review or a quote, not for a certificate. A real batch of a material
// varies by a percent or so, so a mass computed here is never closer than that.
//
// Names are matched exactly up to ASCII case. A near miss such as "6061" must not silently pick
// 6061-T6's neighbour, so a part file that names an unknown material gets no mass rather than a
// wrong one. Folding 'A'..'Z' onto 'a'..'z' by hand keeps the comparison independent of the
// locale, as D-004 requires.
//
// Units: volumes in mm³ in, mass in g out. The kernel's length unit is the millimetre (D-002), and
// densities are stored in g/cm³, so 1 cm³ = 1000 mm³ enters the formula once, in mass_grams.
//
// To add a material: one entry in kMaterials. The test lists every entry, so it needs a line too.
// cad::model. Namespace-level names are constexpr or noexcept pure functions over a fixed table,
// so any of them may be called concurrently from several threads.

#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

namespace cad::model {

// One material: its name as a part file writes it, and its nominal density in g/cm³.
struct Material {
  std::string_view name;
  double density;
};

// The materials a part file may name, with their nominal density in g/cm³.
inline constexpr std::array<Material, 14> kMaterials = {
    Material{"6061-T6", 2.70},
    Material{"7075-T6", 2.81},
    Material{"2024-T3", 2.78},
    Material{"5052-H32", 2.68},
    Material{"304 stainless", 8.00},
    Material{"316 stainless", 8.00},
    Material{"1018 steel", 7.87},
    Material{"4140 steel", 7.85},
    Material{"C360 brass", 8.50},
    Material{"Ti-6Al-4V", 4.43},
    Material{"acetal", 1.41},
    Material{"ABS", 1.05},
    Material{"PEEK", 1.32},
    Material{"nylon 6/6", 1.14},
};

// The nominal density in g/cm³ of `name`, or std::nullopt when the table has no such material.
// `name` is what a part file writes, e.g. "6061-T6". A match needs the same length and every
// character equal after folding 'A'..'Z' onto 'a'..'z', so case is ignored and nothing else is:
// no trimming, no prefix match. "6061", "6061-T6 " and "" give std::nullopt. Returns the first
// matching entry. Cost: a scan of the 14 entries. Safe to call from several threads at once.
inline std::optional<double> material_density(std::string_view name) noexcept {
  const auto fold = [](char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - ('A' - 'a')) : c;
  };
  for (const Material& entry : kMaterials) {
    if (entry.name.size() != name.size())
      continue;
    bool same = true;
    for (std::size_t i = 0; i < name.size(); ++i) {
      if (fold(entry.name[i]) != fold(name[i])) {
        same = false;
        break;
      }
    }
    if (same)
      return entry.density;
  }
  return std::nullopt;
}

// The mass in grams of `volume_mm3` cubic millimetres at `density_g_cm3` g/cm³: exactly
// volume_mm3 * density_g_cm3 / 1000.0, the fixed formula reproducibility depends on (D-004).
// `volume_mm3` may be negative — a volume change gives a negative mass — and zero gives zero.
// Pass a density from material_density. Safe to call from several threads at once.
inline double mass_grams(double volume_mm3, double density_g_cm3) noexcept {
  return volume_mm3 * density_g_cm3 / 1000.0;
}

}  // namespace cad::model
