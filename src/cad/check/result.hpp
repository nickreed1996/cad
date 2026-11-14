// result.hpp — CheckResult: one result of one check, with the names of what it checked
// (SPEC.md §5.5, docs/algorithms/checks.md "What a check is").
//
// A check takes the built part (body and face names), its part file and a RuleSet and gives a list of
// these: one record per rule fired on one entity or pair of entities. SPEC §5.5 requires every result
// to name the entities involved, so `entities` holds the §3.1 names rather than indices, and
// `measured`, `required` and `note` carry the numbers and the reason a person reads next to the name —
// the parts of
//
//     cable_slot.corner[+X+Y]: corner radius 3 < 3.175 required by tool "1/4in endmill"   FAIL
//
// other than their text layout. Results are data, not text: SPEC §5.6 puts them in the diff, which
// compares records field by field, and the line above is what a later task prints from one of these.
// Nothing here formats or compares a result; a check function only fills the fields.
//
// A result records one rule firing, so a caller wanting only the failures filters on `ok`, and one
// grouping by entity filters on `entities`. Order is whatever the check produced (fixed by the
// entity indices it walked, per docs/decisions/D-004), which is part of what the diff compares.
//
// Only <string> and <vector>.
#pragma once

#include <string>
#include <vector>

namespace cad::check {

// One result: rule, the rule's name ("corner_radius", ...); entities, the names involved; measured and
// required, the numbers compared (mm, or a plain ratio); ok, passed; note, what the requirement came
// from (a tool, a rule name) or why it failed.
struct CheckResult {
  std::string rule;
  std::vector<std::string> entities;
  double measured = 0.0;
  double required = 0.0;
  bool ok = true;
  std::string note;
};

}  // namespace cad::check
