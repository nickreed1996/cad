// diff_text_test.cpp — acceptance tests for T-151: change_line and diff_text in
// cad/diff/diff_text.hpp (docs/algorithms/diff.md, "Text form").
//
// - each kind's line exactly, with and without `where`, with empty heads;
// - SPEC §7.1's example line from two real versions of the bracket;
// - diff_text: one line per change, each ending in "\n"; nothing for no changes.
#include "cad/diff/diff_text.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>
#include <vector>

#include "cad/diff/tree_diff.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace df = cad::diff;

namespace {

df::Change make(df::ChangeKind k, std::string where, std::string keyword, std::string old_head, std::string new_head) {
  df::Change c;
  c.kind = k;
  c.where = std::move(where);
  c.keyword = std::move(keyword);
  c.old_head = std::move(old_head);
  c.new_head = std::move(new_head);
  c.path = {"ignored"};
  return c;
}

}  // namespace

CAD_TEST(lines) {
  using K = df::ChangeKind;
  CAD_CHECK(df::change_line(make(K::changed, "op pocket \"cable_slot\"", "depth", "8", "10")) ==
            "~ op pocket \"cable_slot\": depth 8 → 10");
  CAD_CHECK(df::change_line(make(K::changed, "", "param", "wall = 2mm", "wall = 3mm")) ==
            "~ param wall = 2mm → wall = 3mm");
  CAD_CHECK(df::change_line(make(K::changed, "", "foo", "", "x")) == "~ foo → x");
  CAD_CHECK(df::change_line(make(K::changed, "a / b", "foo", "x", "")) == "~ a / b: foo x → (none)");
  CAD_CHECK(df::change_line(make(K::removed, "", "material", "\"6061-T6\"", "")) == "- material \"6061-T6\"");
  CAD_CHECK(df::change_line(make(K::removed, "setup top", "access", "+Z", "ignored")) == "- setup top: access +Z");
  CAD_CHECK(df::change_line(make(K::added, "", "op", "ignored", "hole \"vent\"")) == "+ op hole \"vent\"");
  CAD_CHECK(df::change_line(make(K::added, "op slot \"s\"", "finish", "", "")) == "+ op slot \"s\": finish");
  CAD_CHECK(df::change_line(make(K::moved, "", "op", "face_mill \"a\"", "face_mill \"a\"")) ==
            "> op face_mill \"a\" (moved)");
  CAD_CHECK(df::change_line(make(K::moved, "w", "k", "old", "")) == "> w: k (moved)");
}

CAD_TEST(text) {
  CAD_CHECK(df::diff_text(std::vector<df::Change>{}).empty());
  l::SyntaxTree a;
  l::SyntaxTree b;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize("part \"p\" {\n  units mm\n  material \"x\"\n"
                                        "  op pocket \"cable_slot\" {\n    depth 8\n  }\n}\n"),
                            a, d));
  CAD_REQUIRE(l::parse_file(l::tokenize("part \"p\" {\n  units mm\n  param wall = 2mm\n"
                                        "  op pocket \"cable_slot\" {\n    depth 10\n  }\n}\n"),
                            b, d));
  CAD_CHECK(df::diff_text(df::diff_trees(a, b)) ==
            "- material \"x\"\n"
            "+ param wall = 2mm\n"
            "~ op pocket \"cable_slot\": depth 8 → 10\n");
}
