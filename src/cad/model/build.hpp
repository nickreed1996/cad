// build.hpp — build_part(): a whole parsed part file to the part's body and the name of every face
// (SPEC §0 the worked example, §2.2 the file as an ordered list of ops, §8 the build;
// docs/roadmap.md M5 exit).
//
// The steps, in order, the first failure ending the call: unknown_part_statement, file_units,
// collect_params, read_process, collect_setups, collect_ops, the check that a part with no process has
// an extrude or a revolve as its first shape op, the check that every op kind has a runner, the check
// that no op holds a statement its kind does not take, make_stock (only when the part has a process),
// then each op in file order through run_op. Each collector checks one part of the file and reports its
// own error with the statement it is in, so BuildResult names the statement a person has to fix; a
// failing op adds that runner's RunResult.
//
// A part with no process statement is allowed (D-015): it starts with no body, and an extrude or a
// revolve is the op that makes one, so the first SHAPE op must be an extrude or a revolve. A sketch is
// not a shape (D-050) and the outline of the body is written before the extrude that uses it, so
// sketches are skipped when looking for that first op; a part of sketches only still has no body. Any
// other first shape op has no body to work on and the part is refused with no_process. The check needs
// the op list, so it sits after collect_setups and collect_ops: those errors name a statement and are
// the more useful report, and until the ops have been collected nothing says whether the part opens
// with an extrude or a revolve.
//
// An op kind with no runner is refused before the stock is made, and so is an op that holds a statement
// its kind does not take: a file that cannot be built fully is refused before any work, rather than
// after some of its ops have been applied, and the statement named does not depend on which earlier op
// happens to fail. The unknown statement is checked after the runner check because a kind with no
// runner takes any statement — nothing is known about it — and "cannot be built yet" is the more useful
// thing to hear first. An unknown statement is an error, not a warning: a statement that is read and
// changes nothing lets two files that differ mean the same part, and a typo (dpeth for depth) builds the
// wrong part silently.
//
// The part block's own check (and that of the process and setup blocks in it) comes first, before the
// units, because every later step looks its statements up by keyword: a misspelt one looks to such a
// step like a missing one, so a `unit` statement typed wrong would be blamed on the part as a missing
// units statement, where naming the unknown statement points at the line of the typo. It comes before an
// op's unknown statement for one rule, the outer block first: an op is only read once the part's own
// statements are sound.
//
// On error == op, state is the part as it was before the failing op — a failing runner leaves the
// state unchanged — so the body and names so far are valid and can be shown. Before the stock is made,
// state is empty; a part with no process makes no stock at all, so its state is empty before its first
// op as well, and that op — an extrude — is what makes the body.
//
// On success and on error == op, state is compacted (topo::compact, D-065 point 8): dead records
// removed, live faces renumbered with their names moved along, so the face count, `cad names`, the
// checks and the writers need no `alive` test. It is done once, at the end, because the ops keep their
// handles valid while the part is built (D-009). The steps before the ops have killed nothing, so their
// early returns hand back the state as those steps left it.
//
// Names come from the runners: carry_names and split_names (T-127, T-128) name a boolean op's result,
// recess_names names a recess op's faces. The SPEC §0 worked example therefore reads stock.bottom ...
// top_face.floor, cable_slot.floor, cable_slot.wall[-Y], cable_slot.corner[+X-Y], ..., mount[1].bore,
// mount[1].floor, ..., mount[4].floor.
//
// Determinism (D-004): the same file and tol in the same build give the same body and the same names.
//
// Cost: the sum of the ops, plus the collectors' passes over the part's statements. Thread safety:
// build_part reads the tree and allocates only its result, so separate builds may run on separate
// threads.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/params.hpp"
#include "cad/model/part_statements.hpp"
#include "cad/model/process.hpp"
#include "cad/model/run_contour.hpp"
#include "cad/model/run_edge_break.hpp"
#include "cad/model/run_extrude.hpp"
#include "cad/model/run_fillet.hpp"
#include "cad/model/run_hole.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_pocket.hpp"
#include "cad/model/run_revolve.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/model/run_slot.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/compact.hpp"

namespace cad::model {

// Why build_part stopped. none on success.
enum class BuildError : std::uint8_t {
  none,
  units,        // file_units failed (units = its error, stmt = its stmt)
  params,       // collect_params failed (params = its error, stmt = its stmt, expr = its eval.at)
  process,      // read_process failed (process = its error, stmt and expr = its stmt and expr)
  no_process,   // the part has no process statement and its first shape op is not an extrude or a
                // revolve; sketches before it do not count (stmt = part)
  setups,       // collect_setups failed (setups = its error, stmt = its stmt)
  ops,          // collect_ops failed (ops = its error, stmt = its stmt)
  unsupported,  // an op kind with no runner yet (op = its index, stmt = its statement)
  stock,        // make_stock failed (stock = its error, stmt = the process statement)
  op,           // a runner failed (op = the op's index, stmt = its statement, run = the runner's result)
  statement,    // an op block holds a statement its kind does not take (op = the op's index,
                // stmt = that statement)
  part_statement,  // the part block, or a process or setup block in it, holds a statement it
                   // does not take (stmt = that statement)
};

// A face name an op removed: live before the op ran and carried by no live face after it (D-063).
struct RemovedFace {
  std::string name;            // the face's name
  std::size_t op = 0;          // the index of the op that removed it in the part's op list
  cad::lang::StmtId stmt = 0;  // that op's statement
};

// On success error == none and state is the built part. On failure error, and the fields it names
// above, are set; the others keep their defaults. state is empty before the stock is made, and for a
// part with no process before its first op; after that, on error == op, it is the part as it was
// before the failing op (the ops before it applied).
struct BuildResult {
  BuildError error = BuildError::none;
  PartState state;
  std::size_t op = 0;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  UnitsError units = UnitsError::none;
  ParamError params = ParamError::none;
  ProcessError process = ProcessError::none;
  SetupsError setups = SetupsError::none;
  OpsError ops = OpsError::none;
  cad::ops::StockError stock = cad::ops::StockError::none;
  RunResult run{};
  // The face names the ops that ran without failing removed (D-063, SPEC §3.3.2): in op order, and in
  // face order within an op, each recorded once, so the error for a missing face can name the op that
  // removed it.
  std::vector<RemovedFace> removed;
};

// True for the op kinds with a runner: face_mill, pocket, hole, extrude, contour, revolve,
// edge_break, slot, chamfer, fillet and sketch. False for every other kind.
inline bool has_runner(OpKind k) noexcept {
  return k == OpKind::face_mill || k == OpKind::pocket || k == OpKind::hole ||
         k == OpKind::extrude || k == OpKind::contour || k == OpKind::revolve ||
         k == OpKind::edge_break || k == OpKind::slot || k == OpKind::chamfer ||
         k == OpKind::fillet || k == OpKind::sketch;
}

// The runner for op.kind: run_face_mill, run_pocket, run_hole, run_extrude, run_contour, run_revolve,
// run_edge_break, run_slot, run_chamfer, run_fillet or run_sketch, with the same arguments, returning
// its result.
// Precondition: has_runner(op.kind) (anything else is given to run_hole).
inline RunResult run_op(PartState& state, const OpContext& ctx, const OpRecord& op) {
  switch (op.kind) {
    case OpKind::face_mill:
      return run_face_mill(state, ctx, op);
    case OpKind::pocket:
      return run_pocket(state, ctx, op);
    case OpKind::extrude:
      return run_extrude(state, ctx, op);
    case OpKind::contour:
      return run_contour(state, ctx, op);
    case OpKind::revolve:
      return run_revolve(state, ctx, op);
    case OpKind::edge_break:
      return run_edge_break(state, ctx, op);
    case OpKind::slot:
      return run_slot(state, ctx, op);
    case OpKind::chamfer:
      return run_chamfer(state, ctx, op);
    case OpKind::fillet:
      return run_fillet(state, ctx, op);
    case OpKind::sketch:
      return run_sketch(state, ctx, op);
    default:
      return run_hole(state, ctx, op);
  }
}

// Removes the dead records of s.body (topo::compact) and moves the names with their faces:
// afterwards s.names[f] is the name of face f and s.names.size() == s.body.faces.size().
inline void compact_state(PartState& s) {
  const cad::topo::CompactMap m = cad::topo::compact(s.body);
  std::vector<std::string> names(s.body.faces.size());
  for (std::size_t f = 0; f < m.faces.size() && f < s.names.size(); ++f) {
    if (m.faces[f] == cad::topo::kInvalidIndex)
      continue;
    names[m.faces[f]] = s.names[f];
  }
  s.names = std::move(names);
}

// Build the part whose block is `part` (normally tree.root) with body tolerance tol.
// removed records what each op removed (D-063, SPEC §3.3.2), so the error for a missing face can name
// the op that removed it; see step 8.
//
// state comes back compacted (D-065 point 8): on success, and also on error == op where it is the part
// as it was before the failing op, it holds only live records and one name per face, so a reader of its
// face list needs no `alive` test. The removed history is names, so the renumbering does not touch it.
inline BuildResult build_part(const cad::lang::SyntaxTree& tree, cad::lang::StmtId part, double tol) {
  BuildResult out;
  // 0. no statement the part, a process or a setup block does not take, checked before every other
  // step because each later step looks statements up by keyword: a misspelt one looks to it like a
  // missing one, so the file would be blamed for something it does not say
  const UnknownStmt ups = unknown_part_statement(tree, part);
  if (ups.found) {
    out.error = BuildError::part_statement;
    out.stmt = ups.stmt;
    return out;
  }
  // 1. units
  const FileUnits u = file_units(tree, part);
  if (u.error != UnitsError::none) {
    out.error = BuildError::units;
    out.units = u.error;
    out.stmt = u.stmt;
    return out;
  }
  // 2. params
  const ParamsResult p = collect_params(tree, part);
  if (p.error != ParamError::none) {
    out.error = BuildError::params;
    out.params = p.error;
    out.stmt = p.stmt;
    out.expr = p.eval.at;
    return out;
  }
  // 3. process, then the stock it asks for
  const ProcessResult pr = read_process(tree, part, p.params, u.factor);
  if (pr.error != ProcessError::none) {
    out.error = BuildError::process;
    out.process = pr.error;
    out.stmt = pr.stmt;
    out.expr = pr.expr;
    return out;
  }
  // 4. setups
  const SetupsResult su = collect_setups(tree, part);
  if (su.error != SetupsError::none) {
    out.error = BuildError::setups;
    out.setups = su.error;
    out.stmt = su.stmt;
    return out;
  }
  // 5. ops
  const OpsResult os = collect_ops(tree, part);
  if (os.error != OpsError::none) {
    out.error = BuildError::ops;
    out.ops = os.error;
    out.stmt = os.stmt;
    return out;
  }
  // 5b. a part with no process starts with no body, so its first SHAPE op must be the extrude or
  // revolve that makes it; a sketch is not a shape, and the outline of the body is written before the
  // extrude that uses it, so sketches are skipped here. Decided here because only the op list says
  // whether it does: a setups or ops error is the more specific report and comes first.
  if (!pr.present) {
    std::size_t first = 0;
    while (first < os.ops.size() && !is_shape_op(os.ops[first].kind)) ++first;
    if (first == os.ops.size() ||
        (os.ops[first].kind != OpKind::extrude && os.ops[first].kind != OpKind::revolve)) {
      out.error = BuildError::no_process;
      out.stmt = part;
      return out;
    }
  }
  // 6. every op must have a runner before any work is done
  for (std::size_t i = 0; i < os.ops.size(); ++i) {
    if (has_runner(os.ops[i].kind))
      continue;
    out.error = BuildError::unsupported;
    out.op = i;
    out.stmt = os.ops[i].stmt;
    return out;
  }
  // 6b. no op may hold a statement its kind does not take, checked before any work is done so the
  // report does not depend on which earlier op happens to fail
  for (std::size_t i = 0; i < os.ops.size(); ++i) {
    const UnknownStmt us = unknown_statement(tree, os.ops[i].stmt, os.ops[i].kind);
    if (!us.found)
      continue;
    out.error = BuildError::statement;
    out.op = i;
    out.stmt = us.stmt;
    return out;
  }
  // 7. the stock, only when the part has a process. With none, out.state stays the empty PartState
  // and the first op, an extrude, makes the body
  if (pr.present) {
    cad::ops::StockBuild sb = cad::ops::make_stock(pr.size, tol);
    if (sb.error != cad::ops::StockError::none) {
      out.error = BuildError::stock;
      out.stock = sb.error;
      out.stmt = pr.stmt;
      return out;
    }
    out.state = stock_state(std::move(sb.body));
  }
  // 8. the ops in file order
  const OpContext ctx{&tree, p.params, u.factor, su.setups, tol};
  // The names the live faces carry, in face order. Only live faces: a dead face is not something a
  // reference can name.
  const auto live_names = [](const PartState& s) {
    std::vector<std::string> n;
    for (std::size_t f = 0; f < s.names.size() && f < s.body.faces.size(); ++f) {
      if (s.body.faces[f].alive)
        n.push_back(s.names[f]);
    }
    return n;
  };
  for (std::size_t i = 0; i < os.ops.size(); ++i) {
    const std::vector<std::string> before = live_names(out.state);
    const RunResult r = run_op(out.state, ctx, os.ops[i]);
    if (r.error != RunError::none) {
      out.error = BuildError::op;
      out.op = i;
      out.stmt = os.ops[i].stmt;
      out.run = r;
      // The part before the failing op is reported and compared like a finished part, so it is
      // compacted too (D-065 point 8).
      compact_state(out.state);
      return out;
    }
    // A name in before that no live face carries after the op names a face the op removed (D-063,
    // SPEC §3.3.2). Names, not face indices: a reference is a name, and indices change as faces are
    // added. Face order and op order make the list the same on every run (D-004).
    const std::vector<std::string> after = live_names(out.state);
    for (const std::string& n : before) {
      if (std::find(after.begin(), after.end(), n) != after.end())
        continue;
      if (std::any_of(out.removed.begin(), out.removed.end(),
                      [&n](const RemovedFace& rf) { return rf.name == n; }))
        continue;
      out.removed.push_back(RemovedFace{n, i, os.ops[i].stmt});
    }
  }
  // Once, at the end: the ops keep their handles valid while the part is built (D-009), so
  // renumbering between them would gain nothing (D-065 point 8).
  compact_state(out.state);
  return out;
}

}  // namespace cad::model
