// merge_report_test.cpp — acceptance tests for T-199: conflict_line and conflicts_text
// (cad/diff/merge_report.hpp; docs/algorithms/merge.md, "Conflicts"; SPEC §7.2.2: each conflict is
// reported by entity name).
//
// One line per shape of conflict: changed two ways (parameter, structural, an empty head as
// "(none)"), changed and deleted (both ways round), added twice, two ops at one point, one statement
// moved to two places; with and without a where; the text of several, one per line.
#include "cad/diff/merge_report.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/diff/merge3.hpp"

namespace d = cad::diff;

namespace {

const std::string kArrow = " \xE2\x86\x92 ";

d::Conflict make(d::ConflictKind kind, const std::string& where, const std::string& keyword, const char* base,
                 const char* ours, const char* theirs) {
  d::Conflict c;
  c.kind = kind;
  c.where = where;
  c.keyword = keyword;
  c.in_base = base != nullptr;
  c.in_ours = ours != nullptr;
  c.in_theirs = theirs != nullptr;
  if (base != nullptr) c.base = base;
  if (ours != nullptr) c.ours = ours;
  if (theirs != nullptr) c.theirs = theirs;
  return c;
}

const d::ConflictKind P = d::ConflictKind::parameter;
const d::ConflictKind S = d::ConflictKind::structural;
const d::ConflictKind O = d::ConflictKind::order;

}  // namespace

CAD_TEST(changed_two_ways) {
  CAD_CHECK(d::conflict_line(make(P, "op pocket \"slot\"", "depth", "8", "10", "12")) ==
            "conflict (parameter): op pocket \"slot\": depth 8" + kArrow + "ours: 10, theirs: 12");
  CAD_CHECK(d::conflict_line(make(P, "", "param", "wall = 2mm", "wall = 3mm", "wall = 4mm")) ==
            "conflict (parameter): param wall = 2mm" + kArrow + "ours: wall = 3mm, theirs: wall = 4mm");
  CAD_CHECK(d::conflict_line(make(S, "", "op", "pocket \"slot\"", "pocket \"wire\"", "pocket \"duct\"")) ==
            "conflict (structural): op pocket \"slot\"" + kArrow + "ours: pocket \"wire\", theirs: pocket \"duct\"");
  // Empty heads: the keyword alone on the left, "(none)" on the right.
  CAD_CHECK(d::conflict_line(make(P, "a / b", "finish", "", "", "fine")) ==
            "conflict (parameter): a / b: finish" + kArrow + "ours: (none), theirs: fine");
  CAD_CHECK(d::conflict_line(make(P, "", "finish", "fine", "rough", "")) ==
            "conflict (parameter): finish fine" + kArrow + "ours: rough, theirs: (none)");
}

CAD_TEST(changed_and_deleted) {
  // The statement is shown as the side that still has it has it.
  CAD_CHECK(d::conflict_line(make(S, "", "op", "pocket \"slot\"", "pocket \"wire\"", nullptr)) ==
            "conflict (structural): op pocket \"wire\": changed by ours, deleted by theirs");
  CAD_CHECK(d::conflict_line(make(S, "", "op", "pocket \"slot\"", nullptr, "pocket \"duct\"")) ==
            "conflict (structural): op pocket \"duct\": deleted by ours, changed by theirs");
  CAD_CHECK(d::conflict_line(make(S, "op pocket \"slot\"", "corner_radius", "3", nullptr, "4")) ==
            "conflict (structural): op pocket \"slot\": corner_radius 4: deleted by ours, changed by theirs");
  CAD_CHECK(d::conflict_line(make(S, "", "note", "x", "", nullptr)) ==
            "conflict (structural): note: changed by ours, deleted by theirs");
}

CAD_TEST(added_twice) {
  CAD_CHECK(d::conflict_line(make(S, "", "param", nullptr, "w = 1", "w = 2")) ==
            "conflict (structural): param w = 1: added by both sides, theirs: w = 2");
  CAD_CHECK(d::conflict_line(make(S, "op hole \"m\"", "note", nullptr, "", "")) ==
            "conflict (structural): op hole \"m\": note: added by both sides, theirs: (none)");
}

CAD_TEST(order_conflicts) {
  CAD_CHECK(d::conflict_line(make(O, "", "op", nullptr, "pocket \"rib\"", "pocket \"pad\"")) ==
            "conflict (order): op pocket \"rib\" (ours) and op pocket \"pad\" (theirs) at the same point");
  CAD_CHECK(d::conflict_line(make(O, "group \"g\"", "op", nullptr, "face_mill \"top\"", "face_mill \"top\"")) ==
            "conflict (order): group \"g\": op face_mill \"top\" moved to two different places");
  // The order shape is chosen by the kind, whatever the in_ flags say.
  CAD_CHECK(d::conflict_line(make(O, "", "op", "x", "pocket \"rib\"", "pocket \"pad\"")) ==
            "conflict (order): op pocket \"rib\" (ours) and op pocket \"pad\" (theirs) at the same point");
}

CAD_TEST(several) {
  CAD_CHECK(d::conflicts_text(std::vector<d::Conflict>{}).empty());
  const std::vector<d::Conflict> all = {make(P, "", "units", "mm", "inch", "cm"),
                                        make(O, "", "op", nullptr, "a \"x\"", "a \"x\"")};
  CAD_CHECK(d::conflicts_text(all) == "conflict (parameter): units mm" + kArrow + "ours: inch, theirs: cm\n"
                                      "conflict (order): op a \"x\" moved to two different places\n");
}
