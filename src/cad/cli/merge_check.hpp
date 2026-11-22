// merge_check.hpp — semantic_conflicts(): the semantic conflicts of a three-way merge, the ones a
// merge of statements cannot see (SPEC §7.2.2 "Merge MUST build the result to detect this",
// docs/algorithms/merge.md "Conflicts"). `cad merge` (a later task) calls it on the merged text
// before writing anything.
//
// A semantic conflict is a merged file that is valid text but a broken part. Two kinds, and only
// these two are reported:
//   1. the merged part does not build;
//   2. the merged part fails a check both parents passed, e.g. ours made the pocket deeper, theirs
//      its corners tighter, and each passes alone:
//   conflict (semantic): FAIL cable_slot.corner[+X-Y]: corner_depth_ratio 8.75 > 8 (max_depth_to_radius)
//
// The steps of semantic_conflicts, the first that applies ending the call:
//   1. merge_build the merged text. Not parsed, or a root whose keyword is not "part": "" — there is
//      nothing to build.
//   2. merge_build ours and theirs. If either has not built(): "" — there is no "both parents" to
//      compare with, whatever the merged part does.
//   3. The merged part has not built(): the "does not build" line, then
//      cad::model::build_error_line of the merged tree, merged build and merged_name.
//   4. cad::check::run_checks(tree, build.state, nullptr) for the merged part, ours and theirs. If
//      any has rules_ok false: "" — those results are not measured against the rules the parts asked
//      for.
//   5. For each result of the merged run that failed, in check order: when the same check (same rule,
//      same entity names in the same order) is in both parents' results and passed in both, append
//      "conflict (semantic): " + cad::check::result_line(r) + "\n". Return what was appended.
//
// Why these two: the three-way merge works on statements, so it cannot see that two edits it
// combined cleanly do not fit as geometry — two ops that now share a name, a depth and a radius that
// pass alone and fail together. Only building the result and checking it shows that. And only a
// failure new in the merge is the merge's: a check a parent already failed, or a part a parent could
// not build, was broken before the merge. A check with no counterpart in a parent (an op only one
// side has) is not reported either, because it did not pass in both parents.
//
// Phase 1 limit: a check is matched by the entity names as they are, so a failure on an op one side
// renamed is not reported.
//
// Determinism (D-004): the parses, builds and check runs are deterministic, and the lines come out
// in the merged run's check order.
//
// Cost: three parses, three builds and three check runs. Thread safety: every function reads its
// arguments and its own locals and allocates only what it returns, so separate calls may run on
// separate threads.
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "cad/check/report.hpp"
#include "cad/check/result.hpp"
#include "cad/check/run_checks.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"

namespace cad::cli {

namespace detail {

// One version of a part, as far as it got: parsed; a part (its root's keyword is "part"); the tree;
// the build. A default-constructed value has done nothing yet.
struct MergeBuilt {
  bool parsed = false;   // tokenize and parse_file succeeded
  bool part = false;     // the root statement's keyword is "part"
  cad::lang::SyntaxTree tree;
  cad::model::BuildResult build;

  // True when the part built: part && build.error == cad::model::BuildError::none.
  bool built() const {
    return part && build.error == cad::model::BuildError::none;
  }
};

// Fills out from text: tokenize and parse_file into out.tree, setting parsed; stops there when not
// parsed. Then part = the root's keyword is "part", and stops there when not a part. Then build =
// cad::model::build_part(out.tree, out.tree.root, cad::model::kBuildTolerance). out must be
// default-constructed on entry (parse_file requires an empty tree).
inline void merge_build(std::string_view text, MergeBuilt& out) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(text);
  std::vector<cad::lang::Diagnostic> diagnostics;
  out.parsed = cad::lang::parse_file(tokens, out.tree, diagnostics);
  if (!out.parsed)
    return;
  out.part = out.tree.statements[static_cast<std::size_t>(out.tree.root)].keyword == "part";
  if (!out.part)
    return;
  out.build = cad::model::build_part(out.tree, out.tree.root, cad::model::kBuildTolerance);
}

// The first result of results with the same rule and the same entities as r (same names, same order),
// or nullptr when there is none.
inline const cad::check::CheckResult* same_check(const std::vector<cad::check::CheckResult>& results,
                                                 const cad::check::CheckResult& r) {
  for (const cad::check::CheckResult& c : results) {
    if (c.rule == r.rule && c.entities == r.entities)
      return &c;
  }
  return nullptr;
}

}  // namespace detail

// The semantic conflicts of a merge, as the lines that say them, each ending in '\n'; empty when
// there is none. ours and theirs are the two parents' texts, merged the merged text, and merged_name
// how an error line names the merged file (a path, or "<stdin>"), passed to build_error_line as
// written. The steps are the ones in this file's header; a merged file that is not a part, a parent
// that does not build, and a run whose rules were rejected all give "".
inline std::string semantic_conflicts(std::string_view ours, std::string_view theirs,
                                      std::string_view merged, std::string_view merged_name) {
  detail::MergeBuilt m;
  detail::merge_build(merged, m);
  if (!m.parsed || !m.part)
    return {};
  detail::MergeBuilt a;
  detail::MergeBuilt b;
  detail::merge_build(ours, a);
  detail::merge_build(theirs, b);
  if (!a.built() || !b.built())
    return {};
  if (!m.built())
    return "conflict (semantic): the merged part does not build\n" +
           cad::model::build_error_line(m.tree, m.build, merged_name);
  const cad::check::ChecksRun cm = cad::check::run_checks(m.tree, m.build.state, nullptr);
  const cad::check::ChecksRun ca = cad::check::run_checks(a.tree, a.build.state, nullptr);
  const cad::check::ChecksRun cb = cad::check::run_checks(b.tree, b.build.state, nullptr);
  if (!cm.rules_ok || !ca.rules_ok || !cb.rules_ok)
    return {};
  std::string out;
  for (const cad::check::CheckResult& r : cm.results) {
    if (r.ok)
      continue;
    const cad::check::CheckResult* ra = detail::same_check(ca.results, r);
    const cad::check::CheckResult* rb = detail::same_check(cb.results, r);
    if (ra == nullptr || rb == nullptr || !ra->ok || !rb->ok)
      continue;
    out += "conflict (semantic): " + cad::check::result_line(r) + "\n";
  }
  return out;
}

}  // namespace cad::cli
