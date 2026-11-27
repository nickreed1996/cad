// bom_mass.hpp — bom_mass_text(): an assembly's bill of materials with two more columns, each used
// part's material and the mass of its row (SPEC §6.3, D-040). It only formats: the caller supplies the
// material and the mass of one part per use. A later task feeds it from the loaded part files.
//
//   qty  part     file                rev   material  mass       instances
//   2    bracket  parts/bracket.part  v1.2  6061-T6   296.106 g  left, right
//   1    lid      lid.part            -     ABS       12.5 g     top
//   3 instances of 2 parts
//   mass 308.606 g
//
// The text is bom_text (cad/model/asm_bom.hpp) with these differences and no others.
// Seven cells per row instead of five. The header row is `qty`, `part`, `file`, `rev`, `material`,
// `mass`, `instances`. The first SIX columns are padded to the longest cell in them over all rows (the
// header included, parts and fasteners together) and followed by two spaces; the seventh is not padded.
// A part's row (line l of bill_of_materials, with q = l.instances.size() and pm = masses[l.use])
// carries pm.material in the material cell, or `-` when it is empty, and in the mass cell
// number_text(row) + " g" when pm.grams has a value — row being static_cast<double>(q) * *pm.grams —
// and `-` when it has none. The two cells are independent: a mass with an empty material still prints
// the mass. A fastener's row carries `-` in both new cells.
// After the `N instance(s) of M part(s)` line and (when there is one) the `N fastener(s) of K kind(s)`
// line comes one more line, always: "mass " + number_text(sum) + " g", where sum adds the `row` values
// of the rule above in row order, as doubles, before any rounding. Then, when k rows have `-` in the
// mass cell (part rows with no mass, plus every fastener row) and k > 0: ", " + k +
// " row without a mass" when k == 1, ", " + k + " rows without a mass" when k > 1, then '\n'. So
// "mass 308.606 g\n", "mass 0.75 g, 2 rows without a mass\n", and with nothing at all "mass 0 g\n".
//
// Why the mass of a row is the mass of all its instances: the bill answers what the assembly weighs,
// and the mass of one part is what `cad build` prints for it.
// Why an unknown mass is `-`, never 0, and the total says how many rows it leaves out: a total that
// silently skips a part reads as the whole weight.
// Why fasteners have no mass yet: a designation is not parsed (D-035), so their rows count as rows
// without a mass.
// Why the material is printed as written even when no density is known for it: the reader sees why a
// mass is missing.
// Why this is in `cli` and not next to bom_text in `model`: the number format is
// cad::check::number_text and `model` is below `check` in the module order.
// Why masses is per use and not per row: the caller loads one part per use and need not know which
// uses have instances.
// Cost: the same as bom_text — O(uses × instances + fasteners × kinds). It reads its inputs only and
// writes nothing shared, so it is safe to call from several threads at once.
// Includes: <array>, <cstddef>, <optional>, <span>, <string>, <utility>, <vector>, cad/check/report.hpp,
// cad/model/asm_bom.hpp, cad/model/asm_fasteners.hpp, cad/model/asm_instances.hpp,
// cad/model/asm_uses.hpp.
#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/check/report.hpp"
#include "cad/model/asm_bom.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace cad::cli {

// What the bill needs to know about one used part: the material and the mass it contributes to its row.
struct PartMass {
  // The material as the part file writes it; empty when it writes none, which prints `-`.
  std::string material;
  // The mass of ONE such part, in grams; nothing when it is not known, which prints `-` and keeps the
  // row out of the total.
  std::optional<double> grams;
};

// The bill of an assembly as text, with each part's material and the mass of its row: the seven columns
// and the total line are written above, exactly as the bytes come out. Inputs: `uses`, `instances` and
// `fasteners` the read `use`, `instance` and `fastener` statements, as for bom_text; `masses` one
// PartMass per use. Precondition: masses.size() == uses.size() (not checked); a use with no instance
// has no row and its mass is used by nothing. Returns bom_text's text with the two new cells per row
// and the `mass ... g` line after its total lines. The bytes depend only on the inputs, never on the
// build or the thread count; the widths are counted in bytes. Cost
// O(uses × instances + fasteners × kinds). Reads its inputs only.
inline std::string bom_mass_text(std::span<const cad::model::UseRecord> uses,
                                 std::span<const cad::model::InstanceRecord> instances,
                                 std::span<const cad::model::FastenerRecord> fasteners,
                                 std::span<const PartMass> masses) {
  const std::vector<cad::model::BomLine> lines = cad::model::bill_of_materials(uses, instances);
  const std::vector<cad::model::FastenerLine> flines = cad::model::fastener_lines(fasteners);
  const std::array<std::string, 6> head = {"qty", "part", "file", "rev", "material", "mass"};
  std::array<std::size_t, 6> width{};
  for (std::size_t c = 0; c < head.size(); ++c) width[c] = head[c].size();
  std::vector<std::array<std::string, 6>> cells(lines.size() + flines.size());
  std::vector<std::string> names(cells.size());
  std::size_t total = 0;
  std::size_t missing = 0;
  double sum = 0.0;
  std::string out_;
  for (std::size_t r = 0; r < lines.size(); ++r) {
    const cad::model::UseRecord& u = uses[lines[r].use];
    const PartMass& pm = masses[lines[r].use];
    const std::size_t q = lines[r].instances.size();
    // The row's mass is the mass of one part times the number of instances; the total adds that
    // double, not the printed cell.
    std::string mass_cell("-");
    if (pm.grams.has_value()) {
      const double row = static_cast<double>(q) * *pm.grams;
      sum += row;
      mass_cell = cad::check::number_text(row) + " g";
    } else {
      ++missing;
    }
    cells[r] = {std::to_string(q), u.name, u.path, u.has_rev ? u.rev : std::string("-"),
                pm.material.empty() ? std::string("-") : pm.material, std::move(mass_cell)};
    for (std::size_t k = 0; k < q; ++k) {
      if (k != 0) names[r] += ", ";
      names[r] += instances[lines[r].instances[k]].name;
    }
    total += q;
    for (std::size_t c = 0; c < head.size(); ++c) {
      if (cells[r][c].size() > width[c]) width[c] = cells[r][c].size();
    }
  }
  // A purchased part has no material and no mass: its designation identifies it alone.
  for (std::size_t r = 0; r < flines.size(); ++r) {
    const cad::model::FastenerLine& f = flines[r];
    cells[lines.size() + r] = {std::to_string(f.fasteners.size()), f.designation, "-", "-", "-", "-"};
    for (std::size_t k = 0; k < f.fasteners.size(); ++k) {
      if (k != 0) names[lines.size() + r] += ", ";
      names[lines.size() + r] += fasteners[f.fasteners[k]].name;
    }
    ++missing;
    for (std::size_t c = 0; c < head.size(); ++c) {
      if (cells[lines.size() + r][c].size() > width[c]) width[c] = cells[lines.size() + r][c].size();
    }
  }
  // Every cell is at most `width` wide — the widths are the longest cells — so the padding never
  // underflows.
  const auto row = [&](const std::array<std::string, 6>& cs, const std::string& seventh) {
    for (std::size_t c = 0; c < cs.size(); ++c) {
      out_ += cs[c];
      out_.append(width[c] - cs[c].size(), ' ');
      out_ += "  ";
    }
    out_ += seventh;
    out_ += '\n';
  };
  row(head, "instances");
  for (std::size_t r = 0; r < cells.size(); ++r) row(cells[r], names[r]);
  out_ += std::to_string(total);
  out_ += (total == 1) ? " instance of " : " instances of ";
  out_ += std::to_string(lines.size());
  out_ += (lines.size() == 1) ? " part\n" : " parts\n";
  if (!flines.empty()) {
    out_ += std::to_string(fasteners.size());
    out_ += (fasteners.size() == 1) ? " fastener of " : " fasteners of ";
    out_ += std::to_string(flines.size());
    out_ += (flines.size() == 1) ? " kind\n" : " kinds\n";
  }
  out_ += "mass ";
  out_ += cad::check::number_text(sum);
  out_ += " g";
  if (missing > 0) {
    out_ += ", ";
    out_ += std::to_string(missing);
    out_ += (missing == 1) ? " row without a mass" : " rows without a mass";
  }
  out_ += '\n';
  return out_;
}

}  // namespace cad::cli
