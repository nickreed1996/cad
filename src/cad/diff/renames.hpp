// renames.hpp — the renames a new version records (D-013), and how they map an old build's entity
// names onto the new version's spelling.
//
// A `was "old"` statement inside an `op` records that the op took that name over from another op, so
// the two are the same thing renamed (docs/algorithms/rename.md). The face and check levels of
// `cad diff` need this before comparing: a face's name starts with its op's name (SPEC §3.1), so
// without the record, renaming one op would make every face of that op disappear and reappear under
// its new name, and the diff would report the whole op as changed.
//
// Only the new version's records count: it is the new version that says what was renamed, and an old
// file cannot describe a rename it does not know about yet. A record whose old name is still the name
// of an op in the new version is skipped — the op that has it kept that name, so it cannot be the one
// that was renamed away from it (docs/algorithms/rename.md, "The face and check levels").
//
// An op's base name and the rules for one are detail::parse_op_name's (cad/model/op_list.hpp); a face
// name's op part is the part before its first '.' or '[', the same split `cad names` uses, and it is
// the only part a rename touches: `cable_slot.floor` becomes `cable_groove.floor`, its role suffix
// unchanged.
//
// Cost: op_renames is one pass over the root body's op statements plus one pass over each op's body
// for its `was` statements, with a linear scan of the op names per record (the ops of one part are
// few); rename_face is a linear scan of the renames per name. Thread safety: both read their inputs
// and write only state local to the call, so they may run concurrently on any number of threads.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"

namespace cad::diff {

// One recorded rename: the op's old base name and its current base name.
struct OpRename {
  std::string old_base;
  std::string new_base;
};

// The renames recorded in `tree`, in block order. See the file header.
// Precondition: tree.root and every statement and expression id reachable from it index the tree's
// vectors, as a parsed tree guarantees. Returns an empty vector when the tree records no rename.
inline std::vector<OpRename> op_renames(const cad::lang::SyntaxTree& tree) {
  // An op's base name, or `text` itself when it is not a valid op name.
  const auto base_of = [&tree](const cad::lang::Expr& text) {
    std::string base;
    bool pattern = false;
    std::uint32_t first = 0;
    std::uint32_t last = 0;
    if (cad::model::detail::parse_op_name(text.text, base, pattern, first, last)) return base;
    return std::string(text.text);
  };
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  // The ops of the root body: the statement to walk for `was` records and its base name.
  struct Op {
    cad::lang::StmtId id;
    std::string base;
  };
  std::vector<Op> ops;
  for (const cad::lang::StmtId s : root.body) {
    const cad::lang::Statement& st = tree.statements[static_cast<std::size_t>(s)];
    if (st.keyword != "op" || st.args.size() < 2) continue;
    const cad::lang::Expr& name = tree.exprs[static_cast<std::size_t>(st.args[1])];
    if (name.kind != cad::lang::ExprKind::String) continue;
    ops.push_back(Op{s, base_of(name)});
  }
  std::vector<OpRename> out;
  for (const Op& op : ops) {
    const cad::lang::Statement& st = tree.statements[static_cast<std::size_t>(op.id)];
    for (const cad::lang::StmtId w : st.body) {
      const cad::lang::Statement& rec = tree.statements[static_cast<std::size_t>(w)];
      if (rec.keyword != "was" || rec.args.empty()) continue;
      const cad::lang::Expr& text = tree.exprs[static_cast<std::size_t>(rec.args[0])];
      if (text.kind != cad::lang::ExprKind::String) continue;
      const std::string old_base = base_of(text);
      bool still_named = false;
      for (const Op& other : ops) {
        if (other.base == old_base) {
          still_named = true;
          break;
        }
      }
      if (still_named) continue;
      out.push_back(OpRename{old_base, op.base});
    }
  }
  return out;
}

// `name` with its op part renamed, or unchanged when no rename applies. See the file header for the
// op part. The first rename whose old_base is the op part wins.
inline std::string rename_face(std::string_view name, std::span<const OpRename> renames) {
  const std::size_t cut = name.find_first_of(".[");
  const std::size_t end = cut == std::string_view::npos ? name.size() : cut;
  const std::string_view part = name.substr(0, end);
  for (const OpRename& r : renames) {
    if (r.old_base == part) return r.new_base + std::string(name.substr(end));
  }
  return std::string(name);
}

}  // namespace cad::diff
