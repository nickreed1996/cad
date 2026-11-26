// run_checks.hpp — run_checks(): every phase 1 manufacturing check of a built part in one call
// (docs/algorithms/checks.md, SPEC §5).
//
// What runs, in this order:
//   1. the rule set: the built-in defaults (a default RuleSet), then the project rule file if the
//      caller passed one, then the part's own `process` block — SPEC §5.3's precedence, one
//      apply_rules call per level on the same rule set, which is why the later level wins;
//   2. the corner rules (corner_rules, T-155) for each access direction of the part;
//   3. reach (reach_results, T-232): every face an op cut must be reachable from that op's setup;
//   4. floor and wall thickness (thickness, T-157);
//   5. the hole depth ratios (holes, T-158);
//   6. the machine envelope (envelope_check, T-320) once per setup, when the rule set has an envelope
//      statement — no envelope, no result (D-029).
// A rule file or `process` block that apply_rules rejects ends the call: nothing is checked, so
// ChecksRun holds the error and no results rather than results measured against a rule set the file
// never asked for.
//
// A part with no `process` statement is not checked either. Every check below is a mill_3axis rule,
// and a part that has not said it is milled must not be failed for a tool it never chose: results is
// empty, ok is true, and ChecksRun's has_process says why (D-016, SPEC §5.1). The project rule file of
// a part with no process still runs, and one that apply_rules rejects is still reported.
//
// Why corners go by the setups of the ops that cut them: internal_corners finds the inside corners
// seen from one access direction, and a part is usually built in more than one setup, so a corner
// that a +Z mill leaves as a floor edge is also a corner of a +X view. A corner is therefore kept
// for an axis only when every face it names was cut by an op whose setup is along that axis. Without
// that filter, a second setup from +X would flag the long floor edges of a pocket cut from +Z, which
// an end mill from +Z cuts with its flat end and which no tool has to round. The op's setup is read
// from the part file (op_setup), and a face name is traced to its op by op_of: the text before the
// first '.' or '[', so cable_slot.wall[-Y] belongs to the op cable_slot.
//
// Why the reach check judges each face from the setup of the op that cut it: a part is cut in several
// setups, and a face that is an undercut seen from the top may be the floor of a pocket cut from the
// front. The face's name says which op cut it and the op says which setup, so face_accesses gives
// reach one access direction per face rather than one per part. A stock face is left out — no tool
// cut it — and the zero vector is how reach_results is told to skip a face.
//
// Why the results come in a fixed order — the access directions in setup order, then the reach
// results in face index order, then the thickness results in face index order, then the hole
// results in op order, then the envelope results in setup order — is D-004: the same part always
// gives the same list bit for bit, which is what lets `cad diff` compare two runs' results one by one
// (SPEC §5.6). Nothing here sorts by a pointer or a hash.
//
// Precondition: `state` is what running `tree`'s ops produced, so names[f] is the name of face f of
// `state.body` (PartState's invariant) and the names the results carry are the ones the file gave.
// run_checks reads the parameters, units, setups and ops from `tree` and the geometry from `state`;
// a state built from a different tree is checked against the wrong names and ops.
//
// Cost: the checks' — corner_results walks the corners of each distinct access direction,
// thickness_results meshes the body once and then scans that mesh once per floor or wall face, and
// hole_results reads the type and depth of each hole op; the walks over the tree (parameters, units,
// setups, ops, the process block) are O(statements) each.
//
// Thread safety: run_checks reads `tree`, `state` and `project` and writes only the ChecksRun it
// returns and the rule set inside it, so it is safe to call concurrently on shared read-only inputs
// with one ChecksRun each. Nothing here compares two doubles for equality: an axis test is written
// `std::fabs(dot) >= 1.0 - 1e-9` (AGENTS.md rule 4).
#pragma once

#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/check/corner_rules.hpp"
#include "cad/check/envelope.hpp"
#include "cad/check/holes.hpp"
#include "cad/check/reach.hpp"
#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/check/thickness.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/process.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"

namespace cad::check {

// An op's base name and its setup's access direction.
struct OpAccess {
  std::string op;
  cad::math::Vec3 access{0.0, 0.0, 0.0};
};

// The result of run_checks. rules_ok false: apply_rules failed (rules_error), in the project file when
// project is true, else in the part; results empty, ok false. Otherwise rules is the rule set used,
// results the results in order, ok true when every result passed.
// has_process false: the part has no `process` statement, so no check ran — results empty, ok true,
// rules_ok true, rules what the defaults and the project rule file (if any) give.
struct ChecksRun {
  bool rules_ok = true;
  bool project = false;
  RuleResult rules_error{};
  RuleSet rules;
  std::vector<CheckResult> results;
  bool ok = true;
  bool has_process = true;   // false: the part has no `process` statement, so nothing was checked
};

// The op part of a face name: the text before the first '.' or '[' (all of it if neither occurs).
inline std::string_view op_of(std::string_view name) noexcept {
  const std::size_t p = name.find_first_of(".[");
  if (p == std::string_view::npos) return name;
  return name.substr(0, p);
}

// For each op in order whose op_setup(tree, op.stmt, setups) succeeds: {op.name, that setup's access}.
inline std::vector<OpAccess> op_accesses(const cad::lang::SyntaxTree& tree,
                                         std::span<const cad::model::OpRecord> ops,
                                         std::span<const cad::model::SetupRecord> setups) {
  std::vector<OpAccess> out;
  for (const cad::model::OpRecord& op : ops) {
    const cad::model::SetupRef ref = cad::model::op_setup(tree, op.stmt, setups);
    if (ref.error != cad::model::ArgError::none) continue;
    out.push_back(OpAccess{op.name, setups[ref.index].access});
  }
  return out;
}

// The access direction to judge each face from: for names[f], the access of the first OpAccess in
// acc whose op == op_of(names[f]); {0.0, 0.0, 0.0} when there is none (a stock face, whose "op" is
// `stock`). One entry per name, in order. The comparison is exact.
inline std::vector<cad::math::Vec3> face_accesses(std::span<const OpAccess> acc,
                                                  std::span<const std::string> names) {
  std::vector<cad::math::Vec3> out;
  out.reserve(names.size());
  for (const std::string& name : names) {
    const std::string_view base = op_of(name);
    cad::math::Vec3 access{0.0, 0.0, 0.0};
    for (const OpAccess& a : acc) {
      if (a.op == base) {
        access = a.access;
        break;
      }
    }
    out.push_back(access);
  }
  return out;
}

namespace detail {

// |dot(a, b)| >= 1.0 - 1e-9.
inline bool same_axis(cad::math::Vec3 a, cad::math::Vec3 b) noexcept {
  return std::fabs(cad::math::dot(a, b)) >= 1.0 - 1e-9;
}

// The first OpAccess whose op == op_of(name): same_axis(its access, axis); false when there is none.
inline bool cut_along(std::span<const OpAccess> acc, std::string_view name, cad::math::Vec3 axis) {
  const std::string_view base = op_of(name);
  for (const OpAccess& a : acc) {
    if (a.op == base) return same_axis(a.access, axis);
  }
  return false;
}

}  // namespace detail

// Steps (tree: the part file, already built into state; project: a parsed rule file or nullptr):
//   1. params = collect_params, units = file_units, setups = collect_setups, ops = collect_ops on
//      tree.root (they succeed: the part was built).
//   2. rules = RuleSet{}. If project: apply_rules(*project, project->root, its collect_params' params,
//      its file_units' factor (1.0 if file_units fails), rules); on failure: rules_ok false, project
//      true, rules_error, ok false; return.
//   3. has_process = whether tree.root has a first direct child with keyword "process", set before
//      step 2 so it is set on that step's error return too. Without one: return — results empty, ok
//      true, rules_ok true, rules as step 2 left it.
//   4. apply_rules(tree, that child, params, units.factor, rules); on failure: rules_ok false,
//      rules_error, ok false; return.
//   5. acc = op_accesses(tree, ops, setups). axes = the setups' access directions in order, leaving out
//      one same_axis as an earlier one.
//   6. For each axis in order: each r of corner_results(state.body, state.names, axis, rules), kept
//      when detail::cut_along(acc, e, axis) holds for every e in r.entities.
//   7. Then every result of reach_results(state.body, state.names, face_accesses(acc, state.names)).
//   8. Then every result of thickness_results(state.body, state.names, rules), then every result of
//      hole_results(tree, ops, params, units.factor, rules).
//   9. Then, when rules.has_envelope: p = read_process(tree, tree.root, params.params, units.factor),
//      and when p.error is none and p.present, envelope_check(s.name, s.access, p.size, rules.envelope)
//      for each setup s in setup order.
//   10. ok = every result's ok.
inline ChecksRun run_checks(const cad::lang::SyntaxTree& tree, const cad::model::PartState& state,
                            const cad::lang::SyntaxTree* project) {
  ChecksRun out;
  const cad::model::ParamsResult params = cad::model::collect_params(tree, tree.root);
  const cad::model::FileUnits units = cad::model::file_units(tree, tree.root);
  const cad::model::SetupsResult setups = cad::model::collect_setups(tree, tree.root);
  const cad::model::OpsResult ops = cad::model::collect_ops(tree, tree.root);
  out.rules = RuleSet{};
  // The part's `process` statement, if any. Read before the project rule file so has_process is set
  // on that step's error return too.
  cad::lang::StmtId process = 0;
  bool has_process = false;
  for (const cad::lang::StmtId id : tree.statements[tree.root].body) {
    if (tree.statements[id].keyword != "process") continue;
    process = id;
    has_process = true;
    break;
  }
  out.has_process = has_process;
  if (project != nullptr) {
    const cad::model::ParamsResult pparams = cad::model::collect_params(*project, project->root);
    const cad::model::FileUnits punits = cad::model::file_units(*project, project->root);
    const double pfactor = (punits.error == cad::model::UnitsError::none) ? punits.factor : 1.0;
    out.rules_error = apply_rules(*project, project->root, pparams.params, pfactor, out.rules);
    if (out.rules_error.error != RuleError::none) {
      out.rules_ok = false;
      out.project = true;
      out.ok = false;
      return out;
    }
  }
  if (!has_process) return out;
  out.rules_error = apply_rules(tree, process, params.params, units.factor, out.rules);
  if (out.rules_error.error != RuleError::none) {
    out.rules_ok = false;
    out.ok = false;
    return out;
  }
  const std::vector<OpAccess> acc = op_accesses(tree, ops.ops, setups.setups);
  std::vector<cad::math::Vec3> axes;
  for (const cad::model::SetupRecord& s : setups.setups) {
    bool seen = false;
    for (const cad::math::Vec3 a : axes) {
      if (detail::same_axis(a, s.access)) {
        seen = true;
        break;
      }
    }
    if (!seen) axes.push_back(s.access);
  }
  for (const cad::math::Vec3 axis : axes) {
    const std::vector<CheckResult> corners = corner_results(state.body, state.names, axis, out.rules);
    for (const CheckResult& r : corners) {
      bool keep = true;
      for (const std::string& e : r.entities) {
        if (!detail::cut_along(acc, e, axis)) {
          keep = false;
          break;
        }
      }
      if (keep) out.results.push_back(r);
    }
  }
  const std::vector<cad::math::Vec3> face_acc = face_accesses(acc, state.names);
  for (const CheckResult& r : reach_results(state.body, state.names, face_acc)) {
    out.results.push_back(r);
  }
  for (const CheckResult& r : thickness_results(state.body, state.names, out.rules)) {
    out.results.push_back(r);
  }
  for (const CheckResult& r : hole_results(tree, ops.ops, params.params, units.factor, out.rules)) {
    out.results.push_back(r);
  }
  if (out.rules.has_envelope) {
    const cad::model::ProcessResult p =
        cad::model::read_process(tree, tree.root, params.params, units.factor);
    if (p.error == cad::model::ProcessError::none && p.present) {
      for (const cad::model::SetupRecord& s : setups.setups) {
        out.results.push_back(envelope_check(s.name, s.access, p.size, out.rules.envelope));
      }
    }
  }
  out.ok = true;
  for (const CheckResult& r : out.results) {
    if (!r.ok) {
      out.ok = false;
      break;
    }
  }
  return out;
}

}  // namespace cad::check
