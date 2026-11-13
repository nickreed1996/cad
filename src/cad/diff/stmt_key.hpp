// Key of a statement in its block: the identity used to match the statements of one version of a
// file with the statements of another (docs/algorithms/diff.md, "Identity of a statement in its
// block"). A statement matches a statement of the other version by identity, never by position in
// its block.
//
// The key of a statement, the first rule that applies:
//   1. keyword "op" with at least two arguments whose second is a String: "op " + the base name
//      when cad::model::detail::parse_op_name parses the text, else "op " + the text. An op is its
//      name (SPEC §2.7), and the key holds the base name so that changing a range, mount[1..4] to
//      mount[1..6], is a change of one op rather than a removal and an addition. A name that does
//      not parse is still a key: two statements with that same text are the same op.
//   2. keyword "param" or "setup" with a Name as first argument: keyword + " " + the name. A param
//      or a setup is named, so it is matched by that name.
//   3. Otherwise the keyword alone. The other statements each appear once in a well-formed block,
//      so the keyword tells them apart on its own.
//
// Within a block, repeats of one plain key are told apart by occurrence: material, material#2,
// material#3. The count is over the plain keys of the earlier statements of the block, before any
// suffix, so two statements of the same kind match each other by their order in the block.
//
// A keyword or an op name that changes gives two different keys, so the diff reports a removal and
// an addition; renames come with SPEC §3.5 later.
//
// stmt_key is O(1); block_keys is O(n^2) in the number of statements of one block, because every
// key is compared with the plain keys before it; blocks are small.
// Thread safety: both functions only read tree and body and use no shared state.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"

namespace cad::diff {

// The key of statement s (st = tree.statements[s]), by the rules of this file's header. The second
// argument of an op and the first of a param or a setup are read from tree.exprs; an op whose second
// argument is missing or is not a String, and a param or setup whose first argument is missing or is
// not a Name, fall back to the keyword.
inline std::string stmt_key(const cad::lang::SyntaxTree& tree, cad::lang::StmtId s) {
  const cad::lang::Statement& st = tree.statements[s];
  if (st.keyword == "op" && st.args.size() >= 2) {
    const cad::lang::Expr& name_arg = tree.exprs[st.args[1]];
    if (name_arg.kind == cad::lang::ExprKind::String) {
      std::string base;
      bool pattern = false;
      std::uint32_t first = 0;
      std::uint32_t last = 0;
      if (cad::model::detail::parse_op_name(name_arg.text, base, pattern, first, last)) {
        return "op " + base;
      }
      return "op " + name_arg.text;
    }
  }
  if ((st.keyword == "param" || st.keyword == "setup") && !st.args.empty()) {
    const cad::lang::Expr& name_arg = tree.exprs[st.args[0]];
    if (name_arg.kind == cad::lang::ExprKind::Name) {
      return st.keyword + " " + name_arg.text;
    }
  }
  return st.keyword;
}

// The keys of the statements of one block, in order: key = stmt_key(tree, body[i]) and, if that key
// was already the plain key of n >= 1 earlier statements of the block, key + "#" + (n + 1).
inline std::vector<std::string> block_keys(const cad::lang::SyntaxTree& tree,
                                           std::span<const cad::lang::StmtId> body) {
  std::vector<std::string> keys;
  std::vector<std::string> plains;
  keys.reserve(body.size());
  plains.reserve(body.size());
  for (const cad::lang::StmtId id : body) {
    std::string key = stmt_key(tree, id);
    std::size_t repeats = 0;
    for (const std::string& plain : plains) {
      if (plain == key) ++repeats;
    }
    plains.push_back(key);
    if (repeats == 0) {
      keys.push_back(std::move(key));
    } else {
      keys.push_back(key + "#" + std::to_string(repeats + 1));
    }
  }
  return keys;
}

}  // namespace cad::diff
