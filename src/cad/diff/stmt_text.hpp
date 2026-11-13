// stmt_text.hpp — the canonical text of a statement, what the source diff compares.
//
// The diff module is the source level of the version diff (SPEC §7.1; design note
// docs/algorithms/diff.md). A line diff is not enough: it reports formatting and position rather than
// meaning, so moving an op reads as a delete plus an insert, `depth 8.0` and `depth 8` differ, and a
// change inside an op is shown without the op it belongs to. The source diff instead compares two
// syntax trees statement by statement, so the result is the same however the files are laid out and
// whatever their comments say. This header is the text half of that comparison.
//
// The text is canonical because it comes from format_expr (cad/lang/expr_format.hpp): one spelling
// per meaning, so `8.000` and `8` or `2.0mm` and `2mm` give equal text and only real changes show up
// as changes. Comments and layout never reach it — a statement carries no comments, and the tree it
// is read from needs no reformatting.
//
// The keyword is not part of the head text: the diff matches statements by a key derived from the
// keyword and the op or param name, so two statements with the same key are already known to share
// their keyword. The block is not part of it either: a block is compared statement by statement, not
// as text.
//
// Cost: format_expr's, once per argument and once for the value. Thread safety: both functions only
// read the tree and return a fresh string, so they are safe to call concurrently from any number of
// threads, on the same tree or different ones.
#pragma once

#include <cstddef>
#include <span>
#include <string>

#include "cad/lang/ast.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/lang/parser.hpp"

namespace cad::diff {

// Canonical text of statement s's arguments and value — the head text the source diff compares.
// In: tree, a tree as produced by parse_file, and s, an index into tree.statements (the caller
// guarantees it is in range). With st = tree.statements[s] and nodes = the tree's expression vector:
// each of st.args as format_expr(nodes, argument), joined by one space; then, when st.has_value, a
// space if the text so far is not empty, then "= " and format_expr(nodes, st.value).
// Out: that text; empty when the statement has neither arguments nor a value. The keyword and the
// block are not part of it, so a statement with a block gives the same text with or without it.
// Depends only on the tree, so it is identical in every build and on every thread count.
// May throw std::bad_alloc; nothing else.
inline std::string head_text(const cad::lang::SyntaxTree& tree, cad::lang::StmtId s) {
  const cad::lang::Statement& st = tree.statements[s];
  std::span<const cad::lang::Expr> nodes(tree.exprs);
  std::string out;
  for (std::size_t i = 0; i < st.args.size(); ++i) {
    if (i != 0) out += ' ';
    out += cad::lang::format_expr(nodes, st.args[i]);
  }
  if (st.has_value) {
    if (!out.empty()) out += ' ';
    out += "= ";
    out += cad::lang::format_expr(nodes, st.value);
  }
  return out;
}

// How a diff line shows a statement: its keyword and head text on one line, `op pocket
// "cable_slot"` or `depth 8`.
// In: the same tree and index as head_text. Out: keyword + " " + head_text(tree, s), or the keyword
// alone when the head text is empty — the form a statement with neither arguments nor a value gets
// (`foo`). A statement's block is never in the label.
// Cost: format_expr's, once per argument and once for the value, plus one copy of the keyword.
// May throw std::bad_alloc; nothing else.
inline std::string stmt_label(const cad::lang::SyntaxTree& tree, cad::lang::StmtId s) {
  std::string head = head_text(tree, s);
  if (head.empty()) return tree.statements[s].keyword;
  std::string out = tree.statements[s].keyword;
  out += ' ';
  out += head;
  return out;
}

}  // namespace cad::diff
