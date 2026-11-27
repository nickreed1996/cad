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
// A file that also buys parts writes them as `fastener` statements (D-035, read by collect_fasteners).
// They join the bill after the parts' rows, one row per designation, and bring a second total line:
//
//   qty  part            file                rev   instances
//   2    bracket         parts/bracket.part  v1.2  left, right
//   1    lid             lid.part            -     top
//   3    ISO 4762 M5x12  -                   -     screw_1, screw_2, screw_3
//   1    ISO 7089 5      -                   -     washer_1
//   3 instances of 2 parts
//   4 fasteners of 2 kinds
//
// Why a fastener row has `-` for the file and the rev: a purchased part is identified by its
// designation alone. There is no part file to open and no revision of one (SPEC §6.3, §6.5).
// Why the fasteners are grouped by the exact bytes of the designation: the designation is not parsed
// yet (D-035). Two spellings of one screw are two rows, which is visible and easy to fix, where a
// guess would hide the difference.
// Why those rows come in the order the designations first appear: adding a screw then changes one row
// of the bill instead of moving lines around (D-004).
// Why the two totals are separate lines: parts are made, fasteners are bought. The
// `<total> instance(s) of <lines> part(s)` line counts parts only, exactly as before; the
// `<n> fastener(s) of <k> kind(s)` line follows it only when the bill has at least one fastener row,
// `fastener` singular exactly when n is 1 and `kind` exactly when k is 1.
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
// has none), and the instances' names joined by ", " in the line's order — then one row per fastener
// line: the number of fasteners in it, the designation, `-`, `-`, and those fasteners' names joined by
// ", " in their order. The width of each of the first four columns is the longest cell in it over all
// the rows, parts and fasteners together, the header included, counted in bytes, so a long designation
// widens the `part` column of every row; each of those four cells is printed, then spaces up to its
// column's width, then two more spaces. The fifth cell follows with nothing after it, then '\n'. After
// the rows comes one more line:
// `<total> instance(s) of <lines> part(s)\n`, where `instance` is singular exactly when the total is 1
// and `part` singular exactly when there is one line, so an assembly with nothing at all ends
// "0 instances of 0 parts".
//
// What is not here yet: part metadata (material, mass) joins the bill once the used part files are
// loaded — a later task.
// Cost: O(uses × instances) for the parts and O(fasteners × kinds) for the purchased ones, for all
// three functions. They read their inputs only and write nothing shared, so all are safe to call from
// several threads at once.
#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "cad/model/asm_fasteners.hpp"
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

// One purchased part of the bill: `designation` as written in the `fastener` statement, and
// `fasteners` the indexes into the fasteners that share it, ascending and never empty.
struct FastenerLine {
  std::string designation;
  std::vector<std::size_t> fasteners;
};

// The purchased parts grouped into bill rows. One line per different designation, in the order each
// designation first appears in `fasteners`; designations are compared byte for byte, so two spellings
// of one screw (case, spacing) are two lines. Each line holds its fasteners' indexes, ascending.
// Empty when `fasteners` is empty. Cost O(fasteners × different designations). Reads its input only.
inline std::vector<FastenerLine> fastener_lines(std::span<const FastenerRecord> fasteners) {
  std::vector<FastenerLine> lines;
  for (std::size_t i = 0; i < fasteners.size(); ++i) {
    std::size_t hit = lines.size();
    for (std::size_t r = 0; r < lines.size(); ++r) {
      if (lines[r].designation == fasteners[i].designation) hit = r;
    }
    if (hit == lines.size()) lines.push_back(FastenerLine{fasteners[i].designation, {}});
    lines[hit].fasteners.push_back(i);
  }
  return lines;
}

// The bill of an assembly as text: the header row, the rows of bill_of_materials(uses, instances) in
// that order, then one row per line of fastener_lines(fasteners) in that order — the number of
// fasteners in the line, the designation, `-`, `-`, and the fasteners' names joined by ", " — then the
// `N instance(s) of M part(s)` line, which counts parts and instances only, then (when there is at
// least one fastener line) the `N fastener(s) of K kind(s)` line. The format is at the top of this
// file, given there exactly as written; the column widths are taken over all rows, parts and fasteners
// together. Inputs and precondition as for bill_of_materials, plus `fasteners` the read `fastener`
// statements. The bytes depend only on the inputs, never on the build or the thread count; the widths
// are counted in bytes. Cost O(uses × instances + fasteners × kinds). Reads its inputs only.
inline std::string bom_text(std::span<const UseRecord> uses,
                            std::span<const InstanceRecord> instances,
                            std::span<const FastenerRecord> fasteners) {
  const std::vector<BomLine> lines = bill_of_materials(uses, instances);
  const std::vector<FastenerLine> flines = fastener_lines(fasteners);
  const std::array<std::string, 4> head = {"qty", "part", "file", "rev"};
  std::array<std::size_t, 4> width{};
  for (std::size_t c = 0; c < head.size(); ++c) width[c] = head[c].size();
  std::vector<std::array<std::string, 4>> cells(lines.size() + flines.size());
  std::vector<std::string> names(cells.size());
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
  // A purchased part has no file and no revision: its designation identifies it alone.
  for (std::size_t r = 0; r < flines.size(); ++r) {
    const FastenerLine& f = flines[r];
    cells[lines.size() + r] = {std::to_string(f.fasteners.size()), f.designation, "-", "-"};
    for (std::size_t k = 0; k < f.fasteners.size(); ++k) {
      if (k != 0) names[lines.size() + r] += ", ";
      names[lines.size() + r] += fasteners[f.fasteners[k]].name;
    }
    for (std::size_t c = 0; c < head.size(); ++c) {
      if (cells[lines.size() + r][c].size() > width[c]) width[c] = cells[lines.size() + r][c].size();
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
  return out_;
}

// The bill with nothing bought: `bom_text(uses, instances, {})`, the same bytes as always.
inline std::string bom_text(std::span<const UseRecord> uses,
                            std::span<const InstanceRecord> instances) {
  return bom_text(uses, instances, {});
}


}  // namespace cad::model
