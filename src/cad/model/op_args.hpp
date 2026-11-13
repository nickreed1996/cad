// op_args.hpp — the arguments of one op block: op_setup() for its `setup <name>` statement and
// op_length() for its `<keyword> <expression>` statements. The first op-argument readers of the op list
// (docs/roadmap.md, "The critical path", item 2, after collect_setups and read_process); SPEC §0 and
// §4.3.2.
//
// The two statement forms, as they appear inside an op block (SPEC §0):
//
//     op face_mill "top_face" {
//       setup top
//       depth 1
//     }
//     op pocket "cable_slot" {
//       setup top
//       depth 8
//       corner_radius 3
//     }
//
// A process-native subtractive op MUST name the setup it cuts under (SPEC §4.3.2): the setup's access
// direction says which side the tool comes from, and that is the side the op's depth is measured from.
// op_setup resolves the name to a position in collect_setups' list, because ops refer to their setup by
// name while everything downstream (the op graph, the build) holds the setups in one vector and refers
// to them by index. The name is compared exactly, and the first match wins — collect_setups rejects a
// name used twice in the block, so at most one entry can match.
//
// Why a length goes through evaluate and then as_length: `depth 8`, `depth wall * 2` and
// `depth d + 1mm` all reach the same steps a stock size takes in read_process, so an op argument and a
// parameter and a stock size mean the same thing, and a parameter that changes changes every op that
// uses it. evaluate gives a number written without a unit the dimension {0, 0} and leaves it plain;
// as_length takes such a number in the file's unit (its factor is the caller's file_factor, from
// file_units) and passes a length evaluate already converted to millimetres through unchanged. So what
// comes back is always millimetres, the kernel's only length unit.
//
// Why a length must be finite and > 0: a depth of 0 cuts nothing and a negative depth cuts the wrong
// way, out of the part instead of into it; a radius of 0 is not a round corner and a negative one is
// not a circle; an infinite or NaN millimetre value builds no face. as_length checks nothing and lets
// such a value through (a parameter's value is taken as given by evaluate, and the one multiplication
// of a plain number can overflow), so it is checked here. The test is
// `!(std::isfinite(l.mm) && l.mm > 0.0)`, written that way so a NaN fails it too and no comparison of
// doubles with `==` appears (AGENTS.md rule 4).
//
// Why only direct children are read: an op block's own statements are its arguments; a statement of a
// nested block belongs to that block's operation, not this one, and searching through it would give one
// keyword two owners. Why a second statement with the same keyword is an error even when it repeats the
// first exactly: one meaning per op (D-004 — same input, same build, one result), and two statements
// that disagree are an author's contradiction the file should not resolve silently.
//
// Why missing is an error code and not a default: which statements an op allows, and which of those are
// optional, is that op's business. `depth` is required by a mill op and absent from an op that only
// moves the part; a default here would invent a depth for an op that has no right to one. The caller
// that knows its own keyword list treats missing as "not given" and anything else as an error.
//
// The steps of each function are written above it; the first failure ends the call and is the only
// error reported, with the statement (and for an argument, the expression) to blame. A failure leaves
// the value it would have carried at 0.0, so a caller cannot use one it did not check.
//
// Cost: O(statements in the op block) for find_arg; op_setup adds O(setups) name comparisons;
// op_length adds O(nodes in the argument * params.size()) for the evaluation. Reads its inputs only and
// allocates nothing, so all three are safe to call concurrently on shared read-only trees. No tolerance:
// nothing here compares two doubles for equality.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// Why an op argument could not be read. none on success.
enum class ArgError : std::uint8_t {
  none,
  missing,        // no direct child of the op block has the keyword (stmt = the op statement)
  duplicate,      // a second statement with the keyword in the op block (stmt = the second)
  bad_form,       // op_setup: not exactly `setup <Name>`; op_length: not exactly `<keyword> <expr>`
  unknown_setup,  // op_setup: no setup in the list has that name
  eval,           // op_length: evaluate failed (expr = the argument, eval = evaluate's result)
  not_length,     // op_length: neither a plain number nor a length (expr = the argument)
  not_positive,   // op_length: the length in mm is not finite and > 0 (expr = the argument)
};

// The one statement of an op block with a given keyword.
struct ArgStmt {
  ArgError error = ArgError::none;  // none, missing or duplicate
  cad::lang::StmtId stmt = 0;       // the statement; the op for missing; the second for duplicate
};

// On success error == none, index the setup's position in the list and stmt the `setup` statement.
// On failure index is 0 and stmt as ArgError says (the `setup` statement for bad_form and
// unknown_setup).
struct SetupRef {
  ArgError error = ArgError::none;
  std::size_t index = 0;
  cad::lang::StmtId stmt = 0;
};

// On success error == none, mm the length in millimetres, stmt the statement, expr 0 and eval default.
// On failure mm is 0.0, stmt as ArgError says (the keyword's statement for bad_form, eval, not_length,
// not_positive), expr the argument for eval, not_length and not_positive (0 otherwise), and eval
// evaluate's result for error == eval (default otherwise).
struct LengthArg {
  ArgError error = ArgError::none;
  double mm = 0.0;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The direct child of tree.statements[op].body whose keyword is `keyword`, in order (nested blocks are
// not searched). None: missing with stmt = op. A second one: duplicate with stmt = the second (whatever
// the first one holds). Otherwise none with stmt = that statement.
inline ArgStmt find_arg(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op, std::string_view keyword) {
  ArgStmt out;
  bool found = false;
  cad::lang::StmtId first = 0;
  for (const cad::lang::StmtId id : tree.statements[op].body) {
    if (tree.statements[id].keyword != keyword) continue;
    if (found) {
      out.error = ArgError::duplicate;
      out.stmt = id;
      return out;
    }
    found = true;
    first = id;
  }
  if (!found) {
    out.error = ArgError::missing;
    out.stmt = op;
    return out;
  }
  out.stmt = first;
  return out;
}

// The setup the op names. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "setup"); its error (missing, duplicate) with its stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block and the argument is a Name.
//   3. index = the first i with setups[i].name == the Name's text (exact comparison); none:
//      unknown_setup.
inline SetupRef op_setup(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                         std::span<const SetupRecord> setups) {
  const ArgStmt a = find_arg(tree, op, "setup");
  SetupRef out;
  if (a.error != ArgError::none) {
    out.error = a.error;
    out.stmt = a.stmt;
    return out;
  }
  const cad::lang::Statement& s = tree.statements[a.stmt];
  if (s.args.size() != 1 || s.has_value || s.has_block ||
      tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
    out.error = ArgError::bad_form;
    out.stmt = a.stmt;
    return out;
  }
  const std::string_view name = tree.exprs[s.args[0]].text;
  for (std::size_t i = 0; i < setups.size(); ++i) {
    if (setups[i].name == name) {
      out.index = i;
      out.stmt = a.stmt;
      return out;
    }
  }
  out.error = ArgError::unknown_setup;
  out.stmt = a.stmt;
  return out;
}

// The op's `keyword` statement as a length. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, keyword); its error (missing, duplicate) with its stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value and
//      !s.has_block.
//   3. e = s.args[0]; r = evaluate(tree.exprs, e, params); error: eval with expr e and eval r.
//   4. l = as_length(r.q, file_factor); error: not_length with expr e.
//   5. If !(std::isfinite(l.mm) && l.mm > 0.0): not_positive with expr e. Otherwise mm = l.mm.
// Precondition (both functions): op and every id reachable from it index the tree's vectors (the parser
// guarantees it); file_factor is file_units' factor. Not checked.
inline LengthArg op_length(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op, std::string_view keyword,
                           std::span<const Param> params, double file_factor) {
  const ArgStmt a = find_arg(tree, op, keyword);
  LengthArg out;
  if (a.error != ArgError::none) {
    out.error = a.error;
    out.stmt = a.stmt;
    return out;
  }
  const cad::lang::Statement& s = tree.statements[a.stmt];
  if (s.args.size() != 1 || s.has_value || s.has_block) {
    out.error = ArgError::bad_form;
    out.stmt = a.stmt;
    return out;
  }
  const cad::lang::ExprId e = s.args[0];
  const EvalResult r = evaluate(tree.exprs, e, params);
  if (r.error != EvalError::none) {
    out.error = ArgError::eval;
    out.stmt = a.stmt;
    out.expr = e;
    out.eval = r;
    return out;
  }
  const LengthResult l = as_length(r.q, file_factor);
  if (l.error != LengthError::none) {
    out.error = ArgError::not_length;
    out.stmt = a.stmt;
    out.expr = e;
    return out;
  }
  if (!(std::isfinite(l.mm) && l.mm > 0.0)) {
    out.error = ArgError::not_positive;
    out.stmt = a.stmt;
    out.expr = e;
    return out;
  }
  out.mm = l.mm;
  out.stmt = a.stmt;
  return out;
}

}  // namespace cad::model
