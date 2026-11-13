// process.hpp — read_process(): the process statement of a part block and the size of the stock it
// declares, in millimetres. Second step of the op list on the roadmap (docs/roadmap.md, "The critical
// path", item 2 "process and stock"), after collect_ops; the model module (docs/architecture.md,
// rank 6).
//
// SPEC §5.1 lets a part declare zero or more target processes and §5.2 lets a process declaration give
// stock, shape, size and material. Phase 1 supports one process per part and one process kind,
// mill_3axis, with block stock only (SPEC §5 MVP), so the two statements this reads are:
//
//   process mill_3axis { stock block(100, 60, 20) }
//
// Why no process statement is not an error: SPEC §5.1 requires a part to be able to declare none, and
// with none only the geometric checks run — the result says present = false. Why a second one is:
// phase 1 has one process per part, so two would leave it undefined which one the part is made by.
// SPEC §5's open questions (alternate processes) and its "Later" line (multi-process parts) are for a
// task that supports them.
//
// Where the stock sits: the block occupies x in [0, X], y in [0, Y], z in [0, Z] of the part's own
// coordinates — the SPEC §0 hand trace has a 20 tall stock whose face-milled top is the plane Z = 19,
// with the holes at (10, 10). This file returns the size only; a later task builds the body from it.
//
// Why the sizes go through evaluate and then as_length: a size may be a parameter, an expression or a
// number with a unit written on it, and those mean the same here as in every other statement
// (evaluate, params). A plain number has no dimension, and as_length takes it in the file's unit, so a
// plain block(100, 60, 20) means that many of the file's units, not automatically millimetres; no rule
// of its own about what a bare number means lives here.
//
// Why every size must be finite and > 0: a stock whose side is zero, negative, infinite or NaN bounds
// nothing. The toolpath of a side that is not positive goes the wrong way round a body of no extent,
// and an infinite side has no face to mill to, so such a stock is an error in the file rather than a
// body the later task would fail on.
//
// Why the other statements in the process block are skipped: SPEC §5.2 also names assumptions (tool
// library, machine envelope, minimum tool diameter), and those statements belong to the tasks that
// read them. Rejecting a process block for a statement this file does not need would make every later
// statement a change to this one.
//
// The order of the checks is the order of the steps below: a process statement before a stock
// statement, the statement's form before its value, the sizes left to right. It is the problem a
// person reading the file top to bottom reaches first, and only the first is reported (one error,
// D-004), with the statement id and — for a size — the argument id, so the error can be shown against
// a line of the file.
//
// Floating point: the only comparison of a size with a double is `!(std::isfinite(l.mm) && l.mm > 0.0)`
// (see step 5), so a NaN size fails it the way zero and a negative do, and no test is an == on doubles
// (-Wfloat-equal). The millimetres are as_length's product, one multiplication, so they are the same
// bits in every build (D-004).
//
// Cost: O(statements in the block and the process block) plus three evaluations. Reads its inputs only;
// it allocates nothing beyond its result, so it is safe to call concurrently on shared read-only trees.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// The process kinds phase 1 knows (SPEC §5 MVP).
enum class ProcessKind : std::uint8_t { mill_3axis };

// Why read_process failed. none on success.
enum class ProcessError : std::uint8_t {
  none,
  duplicate,        // a second process statement in the block (stmt = the second)
  bad_form,         // the process statement is not exactly `process <Name> { ... }`
  unknown_process,  // the Name is not mill_3axis (case-sensitive)
  no_stock,         // the process block has no stock statement (stmt = the process statement)
  duplicate_stock,  // a second stock statement in the process block (stmt = the second)
  bad_stock,        // the stock statement is not exactly `stock block(<a>, <b>, <c>)`: see read_process
  eval,             // evaluate failed on a size (expr = that argument, eval = evaluate's result)
  not_length,       // a size is neither a plain number nor a length (expr = that argument)
  not_positive,     // a size in mm is not finite and > 0 (expr = that argument)
};

// On success error == none. present is false when the block has no process statement (then kind,
// size and stmt keep their defaults); otherwise kind is the process, size the stock's X, Y, Z in mm
// and stmt the process statement. On failure present is false, size is {0, 0, 0}, stmt is the statement
// with the error, expr the argument with it (eval, not_length, not_positive; 0 otherwise) and eval
// evaluate's result for error == eval (default otherwise).
struct ProcessResult {
  ProcessError error = ProcessError::none;
  bool present = false;
  ProcessKind kind = ProcessKind::mill_3axis;
  std::array<double, 3> size{0.0, 0.0, 0.0};
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The process statement of block `block` (normally tree.root) and its stock, with sizes evaluated
// against `params` (the block's parameters, collect_params) and plain numbers taken in the file's unit
// (`file_factor`, file_units' factor).
// Steps, the first failure ending the call:
//   1. P = the direct children of tree.statements[block].body with keyword "process", in order. None:
//      return success with present = false. A second one: duplicate at its id.
//   2. With s the process statement: bad_form unless s.args.size() == 1, the argument is a Name,
//      !s.has_value and s.has_block. unknown_process unless the Name's text is "mill_3axis".
//   3. K = the direct children of s.body with keyword "stock", in order (other statements in the
//      process block are skipped; they are for later: tools, machine). None: no_stock at s. A second
//      one: duplicate_stock at its id.
//   4. With k the stock statement: bad_stock at k unless k.args.size() == 1, !k.has_value,
//      !k.has_block, the argument c is a Call, c's callee (children[0]) is a Name with text "block", c
//      has exactly 3 arguments (children.size() == 4) and every arg_names entry is "".
//   5. For i = 0, 1, 2 in order, e = c.children[i + 1]: r = evaluate(tree.exprs, e, params); error:
//      eval with expr e and eval r. l = as_length(r.q, file_factor); error: not_length with expr e. If
//      !(std::isfinite(l.mm) && l.mm > 0.0): not_positive with expr e. Otherwise size[i] = l.mm.
//   6. Success: present = true, kind = mill_3axis, size, stmt = s's id.
// Failure fields as in ProcessResult (stmt is k's id for steps 4 and 5).
// Precondition: block and every id reachable from it index the tree's vectors (the parser guarantees
// it); file_factor is file_units' factor. Not checked.
// Cost: O(statements in the block and the process block) plus three evaluations. Reads its inputs only.
inline ProcessResult read_process(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                                  std::span<const Param> params, double file_factor) {
  ProcessResult out;
  const cad::lang::Statement& outer = tree.statements[block];
  // Step 1: the process statements of the block, in order.
  cad::lang::StmtId process_id = 0;
  bool found = false;
  for (const cad::lang::StmtId id : outer.body) {
    if (tree.statements[id].keyword != "process") continue;
    if (found) {
      out.error = ProcessError::duplicate;
      out.stmt = id;
      return out;
    }
    found = true;
    process_id = id;
  }
  if (!found) return out;
  // Step 2: the form of the process statement and its kind.
  const cad::lang::Statement& s = tree.statements[process_id];
  if (s.args.size() != 1 || s.has_value || !s.has_block ||
      tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
    out.error = ProcessError::bad_form;
    out.stmt = process_id;
    return out;
  }
  if (tree.exprs[s.args[0]].text != "mill_3axis") {
    out.error = ProcessError::unknown_process;
    out.stmt = process_id;
    return out;
  }
  // Step 3: the stock statements of the process block, in order.
  cad::lang::StmtId stock_id = 0;
  bool stock_found = false;
  for (const cad::lang::StmtId id : s.body) {
    if (tree.statements[id].keyword != "stock") continue;
    if (stock_found) {
      out.error = ProcessError::duplicate_stock;
      out.stmt = id;
      return out;
    }
    stock_found = true;
    stock_id = id;
  }
  if (!stock_found) {
    out.error = ProcessError::no_stock;
    out.stmt = process_id;
    return out;
  }
  // Step 4: the form of the stock statement: `stock block(<a>, <b>, <c>)`.
  const cad::lang::Statement& k = tree.statements[stock_id];
  if (k.args.size() != 1 || k.has_value || k.has_block) {
    out.error = ProcessError::bad_stock;
    out.stmt = stock_id;
    return out;
  }
  const cad::lang::Expr& c = tree.exprs[k.args[0]];
  if (c.kind != cad::lang::ExprKind::Call || c.children.size() != 4 ||
      tree.exprs[c.children[0]].kind != cad::lang::ExprKind::Name ||
      tree.exprs[c.children[0]].text != "block") {
    out.error = ProcessError::bad_stock;
    out.stmt = stock_id;
    return out;
  }
  for (const std::string& name : c.arg_names) {
    if (!name.empty()) {
      out.error = ProcessError::bad_stock;
      out.stmt = stock_id;
      return out;
    }
  }
  // Step 5: the three sizes, in order.
  std::array<double, 3> size{0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < size.size(); ++i) {
    const cad::lang::ExprId e = c.children[i + 1];
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = ProcessError::eval;
      out.stmt = stock_id;
      out.expr = e;
      out.eval = r;
      return out;
    }
    const LengthResult l = as_length(r.q, file_factor);
    if (l.error != LengthError::none) {
      out.error = ProcessError::not_length;
      out.stmt = stock_id;
      out.expr = e;
      return out;
    }
    if (!(std::isfinite(l.mm) && l.mm > 0.0)) {
      out.error = ProcessError::not_positive;
      out.stmt = stock_id;
      out.expr = e;
      return out;
    }
    size[i] = l.mm;
  }
  // Step 6: success.
  out.present = true;
  out.kind = ProcessKind::mill_3axis;
  out.size = size;
  out.stmt = process_id;
  return out;
}

}  // namespace cad::model
