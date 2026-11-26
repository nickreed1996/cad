// asm_bom.hpp — bill_of_materials() and bom_text(): the bill of materials of an assembly file, the
// count of what its `use` statements and its `instance` statements add up to (SPEC §6.3). The bill is
// derived from the source and never edited by hand, so two people reading the same file get the same
// bytes.
//
//   use part bracket from "parts/bracket.part" rev "v1.2"
//   use part lid from "lid.part"
//   instance lid "top" at(0, 0, 40)
//   instance bracket "left" at(0, 0, 0)
//   instance bracket "right" at(200, 0, 0) rotate(Z, 180deg)
//
//   qty  part     file                rev   instances
//   2    bracket  parts/bracket.part  v1.2  left, right
//   1    lid      lid.part            -     top
//   3 instances of 2 parts
//
// Why the lines come in the order of the `use` statements and, inside a line, in the order of the
// `instance` statements, never sorted by name (D-004): adding an instance then changes one line of the
// bill instead of moving lines around.
// Why a used part with no instance gets no line: the bill is what has to be made or bought.
// Why `-` for a use with no revision: it keeps the columns countable. An empty cell would shift
// nothing here but would read as a mistake.
// Why the last column is not padded: no line of the bill ends in spaces.
//
// bom_text writes five cells per row: the header row `qty`, `part`, `file`, `rev`, `instances`, then
// one row per bill line — the number of instances, the use's name, its path, its rev (or `-` when it
// has none), and the instances' names joined by ", " in the line's order. The width of each of the
// first four columns is the longest cell in it, the header included, counted in bytes; each of those
// four cells is printed, then spaces up to its column's width, then two more spaces. The fifth cell
// follows with nothing after it, then '\n'. After the rows comes one more line:
// `<total> instance(s) of <lines> part(s)\n`, where `instance` is singular exactly when the total is 1
// and `part` singular exactly when there is one line, so an assembly with nothing at all ends
// "0 instances of 0 parts".
//
// What is not here yet: part metadata (material, mass) joins the bill once the used part files are
// loaded — a later task.
// Cost: O(uses × instances) for both functions. They read their inputs only and write nothing shared,
// so both are safe to call from several threads at once.
#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace cad::model {

// One part of the bill: `use` the index into the uses, and `instances` the indexes into the instances
// of the parts used there, ascending and never empty.
struct BomLine {
  std::size_t use = 0;
  std::vector<std::size_t> instances;
};

// The bill of an assembly as counts. Every use with at least one instance gets a line, in the order of
// `uses`; the line holds every i with instances[i].use == that use, ascending. A use with no instance
// gets no line, so the result can be shorter than `uses` and is empty when nothing is instantiated.
// Inputs: `uses` the read `use` statements, `instances` the read `instance` statements, each
// instances[i].use an index into `uses` (precondition, not checked). Cost O(uses × instances). Reads
// its inputs only.
inline std::vector<BomLine> bill_of_materials(std::span<const UseRecord> uses,
                                              std::span<const InstanceRecord> instances) {
  std::vector<BomLine> lines;
  for (std::size_t u = 0; u < uses.size(); ++u) {
    std::vector<std::size_t> hits;
    for (std::size_t i = 0; i < instances.size(); ++i) {
      if (instances[i].use == u) hits.push_back(i);
    }
    if (!hits.empty()) lines.push_back(BomLine{u, std::move(hits)});
  }
  return lines;
}

// The bill of an assembly as text: the header row, the rows of bill_of_materials(uses, instances) in
// that order, and the `N instance(s) of M part(s)` line — the format at the top of this file, given
// there exactly as written. Inputs and precondition as for bill_of_materials. The bytes depend only on
// the inputs, never on the build or the thread count; the widths are counted in bytes. Cost
// O(uses × instances). Reads its inputs only.
inline std::string bom_text(std::span<const UseRecord> uses,
                            std::span<const InstanceRecord> instances) {
  const std::vector<BomLine> lines = bill_of_materials(uses, instances);
  const std::array<std::string, 4> head = {"qty", "part", "file", "rev"};
  std::array<std::size_t, 4> width{};
  for (std::size_t c = 0; c < head.size(); ++c) width[c] = head[c].size();
  std::vector<std::array<std::string, 4>> cells(lines.size());
  std::vector<std::string> names(lines.size());
  std::size_t total = 0;
  std::string out_;
  for (std::size_t r = 0; r < lines.size(); ++r) {
    const UseRecord& u = uses[lines[r].use];
    cells[r] = {std::to_string(lines[r].instances.size()), u.name, u.path,
                u.has_rev ? u.rev : std::string("-")};
    for (std::size_t k = 0; k < lines[r].instances.size(); ++k) {
      if (k != 0) names[r] += ", ";
      names[r] += instances[lines[r].instances[k]].name;
    }
    total += lines[r].instances.size();
    for (std::size_t c = 0; c < head.size(); ++c) {
      if (cells[r][c].size() > width[c]) width[c] = cells[r][c].size();
    }
  }
  // Every cell is at most `width` wide — the widths are the longest cells — so the padding never
  // underflows.
  const auto row = [&](const std::array<std::string, 4>& cs, const std::string& fifth) {
    for (std::size_t c = 0; c < cs.size(); ++c) {
      out_ += cs[c];
      out_.append(width[c] - cs[c].size(), ' ');
      out_ += "  ";
    }
    out_ += fifth;
    out_ += '\n';
  };
  row(head, "instances");
  for (std::size_t r = 0; r < lines.size(); ++r) row(cells[r], names[r]);
  out_ += std::to_string(total);
  out_ += (total == 1) ? " instance of " : " instances of ";
  out_ += std::to_string(lines.size());
  out_ += (lines.size() == 1) ? " part\n" : " parts\n";
  return out_;
}

}  // namespace cad::model
