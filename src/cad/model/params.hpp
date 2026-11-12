// params.hpp — collect_params(): the named parameters of one block of a parsed file, evaluated in
// file order. The second file of the model module (docs/architecture.md, rank 6); eval.hpp is the first.
//
// What a parameter is for (SPEC §2.5): a named value that the operations of a part refer to, so the
// wall thickness appears in one line of the file and one edit there changes every operation that uses
// it. Without names a size change means editing every statement that repeats the number, and the file
// no longer says which of them are the same decision.
//
// The form is `param <name> = <expression>` (docs/decisions/D-010): the statement keyword `param`,
// exactly one Name argument, a value, no block. The parser knows no keywords, so any statement may
// carry a value; deciding that only `param` takes one and what its shape must be is this file's job,
// and anything else that calls itself `param` is the bad_form error rather than something guessed at.
//
// Why only earlier parameters are visible: each value is evaluated with exactly the parameters
// collected before it, which makes the dependency graph acyclic by construction and the block
// readable top to bottom — what a name means is decided above it, never below. It also means there is
// no ordering search and no cycle to detect: a forward reference (or `param a = a`) is an unknown_name
// from evaluate, an error a person fixes by moving a line, not a graph problem.
//
// Why only the block's direct children: the parameters of a block are its own. A statement inside a
// nested block belongs to that block's parameters, not the part's, and which way a nested block sees
// the block around it is scoping, decided later. A caller that wants a nested block's parameters asks
// for that block by its statement id; statements inside it stay unlooked at there too.
//
// The walk, and the order the checks are made, is written next to collect_params. The first failing
// statement stops it: its error is the one a person would fix first, and after it nothing further can
// be evaluated reliably — the value of a later parameter may depend on the statement that failed. On
// failure the list is empty rather than a useful prefix: a caller that went on to build something
// would have to know that a partial list is not a list of the part's parameters at all, so every
// failure carries no parameters and the statement id, which with the parser's positions is a
// diagnostic pointing at a line of the file.
//
// Why a plain number stays plain: a value is evaluated by evaluate, which converts a unit to the
// kernel units and leaves a number without one at dimension {0, 0}. A file's `units` statement is not
// applied here — this function is not told which of the parameters are lengths and which are counts
// (a hole count and a thickness are both `param`), and guessing from a name would make `param n = 4`
// mean 4 mm in one file and nothing in another. The code that resolves an operation's arguments knows
// what that argument means and applies the file's units there.
//
// Cost: O(params^2) name comparisons — each new name is compared with the ones already collected —
// plus evaluate's cost for each value. Reads its inputs only; it allocates only the result, so it is
// safe to call concurrently on shared read-only trees.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"

namespace cad::model {

// Why collect_params stopped. none on success.
enum class ParamError : std::uint8_t {
  none,
  bad_form,   // a param statement is not exactly `param <name> = <expression>`: see collect_params
  duplicate,  // a param statement defines a name an earlier param statement of the block defined
  eval,       // evaluate failed on the value: see ParamsResult::eval
};

// The result of collect_params: on success error == none and params holds one Param per param
// statement of the block, in file order. On failure params is empty, stmt is the offending statement
// and, for eval, eval is evaluate's result (its error and the node it was found at); eval is
// EvalResult{} otherwise. stmt is 0 on success.
struct ParamsResult {
  ParamError error = ParamError::none;
  std::vector<Param> params;
  cad::lang::StmtId stmt = 0;
  EvalResult eval{};
};

// The parameters of block `block` (a statement id of `tree`; normally tree.root, the part).
// For each id in tree.statements[block].body, in order (direct children only; statements inside
// nested blocks are not looked at), with s = tree.statements[id]:
//   1. s.keyword != "param": skipped (whatever else it is, even if it has a value).
//   2. bad_form unless: s.args.size() == 1, s.has_value, !s.has_block, and
//      tree.exprs[s.args[0]].kind == ExprKind::Name. The name is that node's text.
//   3. duplicate if an earlier collected parameter has the same name.
//   4. ev = evaluate(tree.exprs, s.value, the parameters collected so far); if ev.error != none:
//      eval, with ParamsResult::eval = ev.
//   5. append Param{name, ev.q}.
// The first failing statement in that order stops the walk: error is set, stmt its id, params empty.
// A value keeps evaluate's meaning: a plain number stays plain (the file's units statement is applied
// later, by the code that knows which values are lengths).
// Precondition: block indexes tree.statements, every id of that statement's body and every args entry
// and value of a param statement index the vectors they name, as the parser guarantees. None of this
// is checked here.
// Cost: O(params^2) name comparisons plus evaluate's cost per value. Reads its inputs only.
inline ParamsResult collect_params(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block) {
  ParamsResult out;
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "param") continue;
    // The args check comes first so args[0] is only read when there is one argument.
    if (s.args.size() != 1 || !s.has_value || s.has_block ||
        tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
      out.error = ParamError::bad_form;
      out.stmt = id;
      out.params.clear();
      return out;
    }
    const std::string name = tree.exprs[s.args[0]].text;
    for (const Param& p : out.params) {
      if (p.name == name) {
        out.error = ParamError::duplicate;
        out.stmt = id;
        out.params.clear();
        return out;
      }
    }
    const EvalResult ev = evaluate(tree.exprs, s.value, std::span<const Param>(out.params.data(), out.params.size()));
    if (ev.error != EvalError::none) {
      out.error = ParamError::eval;
      out.stmt = id;
      out.eval = ev;
      out.params.clear();
      return out;
    }
    out.params.push_back(Param{name, ev.q});
  }
  return out;
}

}  // namespace cad::model
