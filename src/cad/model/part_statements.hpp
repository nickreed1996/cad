// Which statements a part, process or setup block may hold: block_takes and
// unknown_part_statement.
//
// The part block and its process and setup blocks read their statements by keyword. A keyword the
// block does not know was silently ignored — `parm w = 2`, `finish anodized` or a misspelt
// `acess +Z` built the part as if the statement were not there. This header answers, for one of
// these three blocks, which keywords it reads and which statement (if any) in it it does not know.
// The build reports what this finds.
//
//   part "bracket" {
//     units mm
//     process mill_3axis {
//       stock block(100, 60, 20)
//       coolant flood          <- found (a process block does not take it)
//     }
//     setup top { access +Z }
//     finish anodized          <- found if the one above is removed
//   }
//
// Keywords per block (compared exactly, case-sensitively):
//   part:    units, material, param, process, setup, op
//   process: stock, tool, rule, drill, tap, envelope
//   setup:   access
// Anything else is not taken, including a BlockKind value that is no enumerator.
//
// Order: the part's direct children in file order; for a `process` or `setup` child, its own
// children next, so an unknown statement inside a setup block is found before an unknown part-level
// statement after that setup. Nothing deeper is searched (a tool's or a stock's block is that
// statement's business), and a known statement's form — twice, no argument, a value — is not judged
// here; its reader reports that.
//
// An `op` block is not searched: its statements depend on the op kind, and unknown_statement
// (cad/model/op_statements.hpp) already answers that kind by kind. `was` is not a part-level
// statement: the rename record belongs to the op that was renamed (docs/algorithms/rename.md), so at
// the part level it would rename nothing. These blocks get closed lists rather than any keyword
// being accepted, because a statement that is read and changes nothing lets two files that differ
// mean the same part, and a typo is silent. A statement a later task makes the build read (a sketch,
// say) is added to its block's list here.
//
// Cost: O(direct children of the part plus those of its process and setup blocks), a few string
// comparisons each. Reads its inputs only, so it is safe to call concurrently on shared read-only
// trees.
#pragma once

#include <cstdint>
#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_statements.hpp"

namespace cad::model {

// The three kinds of block this header knows.
enum class BlockKind : std::uint8_t { part, process, setup };

// May a block of this kind hold, as a direct child, a statement with this keyword?
inline bool block_takes(BlockKind kind, std::string_view keyword) noexcept {
  switch (kind) {
    case BlockKind::part: {
      static constexpr std::string_view kPart[] = {"units", "material", "param",
                                                   "process", "setup", "op"};
      for (std::string_view known : kPart) {
        if (known == keyword) return true;
      }
      return false;
    }
    case BlockKind::process: {
      static constexpr std::string_view kProcess[] = {"stock", "tool", "rule", "drill", "tap",
                                                      "envelope"};
      for (std::string_view known : kProcess) {
        if (known == keyword) return true;
      }
      return false;
    }
    case BlockKind::setup: {
      static constexpr std::string_view kSetup[] = {"access"};
      for (std::string_view known : kSetup) {
        if (known == keyword) return true;
      }
      return false;
    }
  }
  return false;
}

// The first statement, in file order, that the part block or one of its process or setup blocks does
// not take. Only those two levels are searched: an `op` block and any block below a process or setup
// child are left alone, and a known statement's form is not judged here; its reader reports that.
// Returns {false, 0} when the part and its process and setup blocks take everything. `part` indexes
// tree.statements.
inline UnknownStmt unknown_part_statement(const cad::lang::SyntaxTree& tree,
                                          cad::lang::StmtId part) {
  for (const cad::lang::StmtId id : tree.statements[part].body) {
    const std::string_view keyword = tree.statements[id].keyword;
    if (!block_takes(BlockKind::part, keyword)) return {true, id};
    if (keyword != "process" && keyword != "setup") continue;
    const BlockKind inner = keyword == "process" ? BlockKind::process : BlockKind::setup;
    for (const cad::lang::StmtId child : tree.statements[id].body) {
      if (!block_takes(inner, tree.statements[child].keyword)) return {true, child};
    }
  }
  return {};
}

}  // namespace cad::model
