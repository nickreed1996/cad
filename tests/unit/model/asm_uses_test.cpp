// asm_uses_test.cpp — acceptance tests for T-324: collect_uses in cad/model/asm_uses.hpp (D-031).
//
// - `use part <name> from "<path>" [rev "<text>"]` statements of an assembly, in file order, with
//   their statement; other statements are skipped; nested blocks are not searched;
// - errors with the statement: bad form (every way), bad name, duplicate, bad path, bad rev; the
//   order of the checks; the first error in file order wins; uses empty on error.
#include "cad/model/asm_uses.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::UsesError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

std::string asmb(std::string_view body) { return "assembly \"a\" {\n" + std::string(body) + "}\n"; }

// The body fails with e at the statement on line `line` (the assembly statement is line 1), no uses.
bool fails(std::string_view body, E e, std::uint32_t line) {
  const l::SyntaxTree t = parse(asmb(body));
  if (t.statements.empty()) return false;
  const m::UsesResult r = m::collect_uses(t, t.root);
  return r.error == e && r.uses.empty() && t.statements[r.stmt].line == line && t.statements[r.stmt].keyword == "use";
}

// The one use statement `stmt` alone in an assembly: its error.
E one(std::string_view stmt) {
  const l::SyntaxTree t = parse(asmb("  " + std::string(stmt) + "\n"));
  if (t.statements.empty()) return static_cast<E>(99);
  const m::UsesResult r = m::collect_uses(t, t.root);
  if (r.error == E::none && r.uses.size() != 1) return static_cast<E>(98);
  if (r.error != E::none && (!r.uses.empty() || t.statements[r.stmt].keyword != "use")) return static_cast<E>(97);
  return r.error;
}

}  // namespace

CAD_TEST(the_enum) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_form) == 1 && static_cast<int>(E::bad_name) == 2 &&
            static_cast<int>(E::duplicate) == 3 && static_cast<int>(E::bad_path) == 4 &&
            static_cast<int>(E::bad_rev) == 5);
}

CAD_TEST(uses_in_file_order) {
  const l::SyntaxTree t = parse(asmb("  use part bracket from \"parts/bracket.part\" rev \"v1.2\"\n"
                                     "  instance bracket \"left\" at (0, 0, 0)\n"
                                     "  use part lid_2 from \"lid.part\"\n"
                                     "  group { use part inner from \"x.part\" }\n"
                                     "  use part plate from \"../shared/a b/plate.part\" rev \"3f2a9c\"; use part p from \"a.part\"\n"));
  CAD_REQUIRE(!t.statements.empty());
  const m::UsesResult r = m::collect_uses(t, t.root);
  CAD_REQUIRE(r.error == E::none && r.uses.size() == 4u);
  CAD_CHECK(r.uses[0].name == "bracket" && r.uses[0].path == "parts/bracket.part" && r.uses[0].has_rev &&
            r.uses[0].rev == "v1.2" && t.statements[r.uses[0].stmt].line == 2u);
  CAD_CHECK(r.uses[1].name == "lid_2" && r.uses[1].path == "lid.part" && !r.uses[1].has_rev && r.uses[1].rev.empty() &&
            t.statements[r.uses[1].stmt].line == 4u);
  CAD_CHECK(r.uses[2].name == "plate" && r.uses[2].path == "../shared/a b/plate.part" && r.uses[2].has_rev &&
            r.uses[2].rev == "3f2a9c" && t.statements[r.uses[2].stmt].line == 6u);
  CAD_CHECK(r.uses[3].name == "p" && r.uses[3].path == "a.part" && t.statements[r.uses[3].stmt].line == 6u &&
            r.uses[3].stmt > r.uses[2].stmt);
  for (const m::UseRecord& u : r.uses) CAD_CHECK(t.statements[u.stmt].keyword == "use");
  // a nested block can be asked for its own
  for (l::StmtId i = 0; i < t.statements.size(); ++i) {
    if (t.statements[i].keyword != "group") continue;
    const m::UsesResult g = m::collect_uses(t, i);
    CAD_CHECK(g.error == E::none && g.uses.size() == 1u && g.uses[0].name == "inner" && g.uses[0].path == "x.part");
  }
  // none at all
  const l::SyntaxTree e = parse(asmb("  instance bracket \"left\" at (0, 0, 0)\n"));
  CAD_REQUIRE(!e.statements.empty());
  const m::UsesResult n = m::collect_uses(e, e.root);
  CAD_CHECK(n.error == E::none && n.uses.empty());
}

CAD_TEST(the_form) {
  CAD_CHECK(one("use part b from \"b.part\"") == E::none);
  CAD_CHECK(one("use part b from \"b.part\" rev \"1\"") == E::none);
  CAD_CHECK(one("use") == E::bad_form);
  CAD_CHECK(one("use part b") == E::bad_form);
  CAD_CHECK(one("use part b from") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" rev") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" rev \"1\" \"2\"") == E::bad_form);
  CAD_CHECK(one("use Part b from \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use assembly b from \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use \"part\" b from \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use part \"b\" from \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use part b.c from \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use part b into \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use part b \"from\" \"b.part\"") == E::bad_form);
  CAD_CHECK(one("use part b from b") == E::bad_form);
  CAD_CHECK(one("use part b from 5") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" at \"1\"") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" \"rev\" \"1\"") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" rev v1") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" rev 1.2") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" = 1") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" { }") == E::bad_form);
  CAD_CHECK(one("use part b from \"b.part\" rev \"1\" { }") == E::bad_form);
}

CAD_TEST(the_name) {
  CAD_CHECK(one("use part b_2 from \"b.part\"") == E::none);
  CAD_CHECK(one("use part Bracket from \"b.part\"") == E::bad_name);
  CAD_CHECK(one("use part bRacket from \"b.part\"") == E::bad_name);
  CAD_CHECK(one("use part X from \"b.part\"") == E::bad_name);
  CAD_CHECK(fails("  use part a from \"a.part\"\n  use part b from \"b.part\"\n  use part a from \"c.part\"\n", E::duplicate, 4));
  CAD_CHECK(fails("  use part a from \"a.part\"\n  use part a from \"a.part\" rev \"2\"\n", E::duplicate, 3));
  // the same file under two names is fine
  const l::SyntaxTree t = parse(asmb("  use part a from \"a.part\"\n  use part b from \"a.part\"\n"));
  CAD_REQUIRE(!t.statements.empty());
  CAD_CHECK(m::collect_uses(t, t.root).uses.size() == 2u);
}

CAD_TEST(the_path) {
  CAD_CHECK(m::detail::use_path_ok("b.part") && m::detail::use_path_ok("a/b.part") && m::detail::use_path_ok("../b.part") &&
            m::detail::use_path_ok("a b/c.part") && m::detail::use_path_ok("x.part.part") &&
            m::detail::use_path_ok("a/.part"));
  CAD_CHECK(!m::detail::use_path_ok("") && !m::detail::use_path_ok(".part") && !m::detail::use_path_ok("part") &&
            !m::detail::use_path_ok("b.par") && !m::detail::use_path_ok("b.PART") && !m::detail::use_path_ok("b.part ") &&
            !m::detail::use_path_ok("b.parts") && !m::detail::use_path_ok("bpart") && !m::detail::use_path_ok("b.asm") &&
            !m::detail::use_path_ok("b.part/") && !m::detail::use_path_ok("bx.partx"));
  CAD_CHECK(!m::detail::use_path_ok("/b.part") && !m::detail::use_path_ok("/a/b.part") && m::detail::use_path_ok("a//b.part"));
  CAD_CHECK(!m::detail::use_path_ok("a\\b.part") && !m::detail::use_path_ok("\\b.part") && !m::detail::use_path_ok("a/b\\.part"));
  CAD_CHECK(one("use part b from \"\"") == E::bad_path);
  CAD_CHECK(one("use part b from \"b.step\"") == E::bad_path);
  CAD_CHECK(one("use part b from \"/abs/b.part\"") == E::bad_path);
  CAD_CHECK(one("use part b from \"a\\\\b.part\"") == E::bad_path);
  CAD_CHECK(one("use part b from \"b.part\" rev \"\"") == E::bad_rev);
  CAD_CHECK(one("use part b from \"b.part\" rev \" \"") == E::none);
}

CAD_TEST(the_order_of_the_checks) {
  // within one statement: form, name, duplicate, path, rev
  CAD_CHECK(one("use part B from \"\" rev") == E::bad_form);
  CAD_CHECK(one("use part B from \"\" rev \"\"") == E::bad_name);
  CAD_CHECK(fails("  use part a from \"a.part\"\n  use part a from \"\" rev \"\"\n", E::duplicate, 3));
  CAD_CHECK(one("use part b from \"x\" rev \"\"") == E::bad_path);
  // across statements: the first in file order
  CAD_CHECK(fails("  use part a from \"a.part\"\n  use part b from \"x\"\n  use part C from \"c.part\"\n  use part\n",
                  E::bad_path, 3));
  CAD_CHECK(fails("  use part\n  use part b from \"x\"\n", E::bad_form, 2));
  // an error after good ones leaves no uses (checked by fails), and a good file after is untouched
  CAD_CHECK(fails("  use part a from \"a.part\"\n  mate x\n  use part b from \"b.part\" rev \"\"\n", E::bad_rev, 4));
}
