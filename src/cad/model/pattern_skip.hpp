// pattern_skip.hpp — read_skip(): the `skip [2, 5]` statement of a pattern op, the instance numbers
// it removes from the op's name range (SPEC §3.4.2: removing or skipping an instance MUST NOT
// renumber the others).
//
//   op hole "mount[1..6]" {
//     ...
//     pattern grid(origin: (10, 10), pitch: (40, 40), count: (3, 2))
//     skip [2, 5]
//   }
//
// read_skip returns the numbers the list holds — 2 and 5 above, so `mount[2]` and `mount[5]` are not
// made and `mount[3]` stays `mount[3]`. This is the reader only; running the op is a later task.
//
// Why the numbers are the op name's numbers and not positions in the range: `skip [2]` in
// `mount[3..8]` would otherwise mean `mount[4]`, and the file would say one number while the part
// carried another. So with `mount[3..8]`, 2 is not_index and 3 is the first instance.
// Why a repeat is an error: `skip [2, 2]` is a typo for something else more often than it is meant,
// and otherwise two files that differ would mean the same part.
// Why a list naming every instance is an error: an op that makes nothing should be deleted, not
// skipped away; and again two files that differ would mean the same part.
// Why no skip statement is not an error (unlike a missing pattern): skipping is optional.
// Why the evaluation takes no file unit factor: an instance number is a plain number, so `2mm` is
// not_index whatever the file's units.
//
// skip holds the numbers in the order written, not sorted.
// Cost: O(statements in the op block) for find_arg, one evaluation per element, O(elements squared)
// for the repeat test — the lists are short. Reads its inputs only.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/pattern.hpp"

namespace cad::model {

// On success error == none and skip holds the instance numbers in the order written (empty when the op
// has no skip statement, and then stmt is 0); expr 0, eval default. On failure skip is empty, stmt the
// skip statement (the second one for duplicate), expr the node the error names (0 for duplicate and
// bad_form), eval evaluate's result for error == eval.
struct SkipResult {
  PatternError error = PatternError::none;
  std::vector<std::uint32_t> skip;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The instance numbers the op block `op` skips. `first` and `last` are the bounds of the op name's
// range (`mount[1..6]`: 1 and 6); precondition 1 <= first <= last, not checked. Steps, the first
// failure ending the call:
//   1. a = find_arg(tree, op, "skip"). missing: the default result — no statement, nothing skipped,
//      not an error. Otherwise stmt = a.stmt; duplicate: error duplicate.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block and the argument (tree.exprs[s.args[0]]) is a List.
//   3. For each element e of the list in order: r = evaluate(tree.exprs, e, params); an error: eval,
//      expr = e, eval = r. Then with x = r.q.value: not_index (expr = e) unless r.q.dim == Dim{0, 0},
//      x >= static_cast<double>(first), x <= static_cast<double>(last) and !(std::floor(x) < x).
//      k = static_cast<std::uint32_t>(x). repeated (expr = e) when k is already in the list read so
//      far. Otherwise k joins the list.
//   4. all_skipped (expr = the list, s.args[0]) when the list has as many entries as the range has
//      instances (last - first + 1; the entries are distinct and in range, so that is every one).
//   5. skip = the list, in the order written.
// The numbers are collected in a local vector and moved into the result only at step 5, so a failure
// leaves skip empty.
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to
// the op's expressions, as evaluate takes them.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it).
inline SkipResult read_skip(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                            std::span<const Param> params, std::uint32_t first, std::uint32_t last) {
  SkipResult out;
  // 1. the skip statement, if the op has one.
  const ArgStmt a = find_arg(tree, op, "skip");
  if (a.error == ArgError::missing) return out;
  out.stmt = a.stmt;
  if (a.error == ArgError::duplicate) {
    out.error = PatternError::duplicate;
    return out;
  }
  // 2. `skip <List>`, one argument, no value, no block.
  const cad::lang::Statement& s = tree.statements[a.stmt];
  if (s.args.size() != 1 || s.has_value || s.has_block ||
      tree.exprs[s.args[0]].kind != cad::lang::ExprKind::List) {
    out.error = PatternError::bad_form;
    return out;
  }
  // 3. every element, in order. The list stays local until step 4 passes, so a failure skips nothing.
  const cad::lang::Expr& list = tree.exprs[s.args[0]];
  std::vector<std::uint32_t> nums;
  for (std::size_t i = 0; i < list.children.size(); ++i) {
    const cad::lang::ExprId e = list.children[i];
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = PatternError::eval;
      out.expr = e;
      out.eval = r;
      return out;
    }
    const double x = r.q.value;
    if (!(r.q.dim == Dim{0, 0}) || !(x >= static_cast<double>(first)) ||
        !(x <= static_cast<double>(last)) || std::floor(x) < x) {
      out.error = PatternError::not_index;
      out.expr = e;
      return out;
    }
    const std::uint32_t k = static_cast<std::uint32_t>(x);
    for (std::size_t j = 0; j < nums.size(); ++j) {
      if (nums[j] == k) {
        out.error = PatternError::repeated;
        out.expr = e;
        return out;
      }
    }
    nums.push_back(k);
  }
  // 4. the list may not name the whole range.
  if (nums.size() == static_cast<std::size_t>(last - first + 1)) {
    out.error = PatternError::all_skipped;
    out.expr = s.args[0];
    return out;
  }
  // 5. the numbers, in the order written.
  out.skip = std::move(nums);
  return out;
}

}  // namespace cad::model
