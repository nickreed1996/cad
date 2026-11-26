// asm_mates_test.cpp — acceptance tests for T-332: collect_mates in cad/model/asm_mates.hpp
// (SPEC §6.2, D-034).
//
// - `mate <kind>(<instance>.<face>, <instance>.<face>)` statements in file order: the kind, each
//   side's instance, face name (as `cad names` spells it) and expression;
// - errors with the statement and the expression: bad form, unknown kind, bad reference, unknown
//   instance, same instance; the order of the checks; first error in file order; mates empty on
//   error.
#include "cad/model/asm_mates.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::MatesError;

namespace {

struct Got {
  l::SyntaxTree t;
  m::MatesResult r;
  bool parsed = false;
};

// An assembly with the instances base (0), lid (1) and lid_2 (2) on lines 4 to 6; `body` starts at line 7.
Got get(std::string_view body) {
  Got g;
  std::vector<l::Diagnostic> d;
  const std::string src = "assembly \"a\" {\n  use part box from \"b.part\"\n  use part cover from \"c.part\"\n"
                          "  instance box \"base\" at(0, 0, 0)\n  instance cover \"lid\" at(0, 0, 40)\n"
                          "  instance cover \"lid_2\" at(0, 0, 80)\n" + std::string(body) + "}\n";
  if (!l::parse_file(l::tokenize(src), g.t, d)) return g;
  const m::UsesResult u = m::collect_uses(g.t, g.t.root);
  const m::InstancesResult in = m::collect_instances(g.t, g.t.root, u.uses);
  if (u.error != m::UsesError::none || in.error != m::InstancesError::none || in.instances.size() != 3) return g;
  g.parsed = true;
  g.r = m::collect_mates(g.t, g.t.root, in.instances);
  return g;
}

std::string sx(const Got& g, l::ExprId e) { return l::to_sexpr(g.t.exprs, e); }

// The one statement fails with e; `at` is the S-expression of the expression blamed ("" for none).
bool one(std::string_view stmt, E e, std::string_view at) {
  const Got g = get("  " + std::string(stmt) + "\n");
  if (!g.parsed || g.r.error != e || !g.r.mates.empty()) return false;
  if (g.t.statements[g.r.stmt].line != 7u || g.t.statements[g.r.stmt].keyword != "mate") return false;
  return at.empty() ? g.r.expr == 0u : sx(g, g.r.expr) == at;
}

bool good(std::string_view stmt) {
  const Got g = get("  " + std::string(stmt) + "\n");
  return g.parsed && g.r.error == E::none && g.r.mates.size() == 1u && g.r.stmt == 0u && g.r.expr == 0u;
}

}  // namespace

CAD_TEST(the_enums) {
  CAD_CHECK(static_cast<int>(m::MateKind::concentric) == 0 && static_cast<int>(m::MateKind::coincident) == 1);
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_form) == 1 && static_cast<int>(E::unknown_kind) == 2 &&
            static_cast<int>(E::bad_ref) == 3 && static_cast<int>(E::unknown_instance) == 4 &&
            static_cast<int>(E::same_instance) == 5);
}

CAD_TEST(mates_in_file_order) {
  const Got g = get("  mate concentric(base.mount[1].bore, lid.hole[1].bore)\n"
                    "  fastener \"x\"\n"
                    "  mate coincident(lid_2.stock.bottom, base.top_face.floor)\n"
                    "  group { mate coincident(base.a, lid.b) }\n"
                    "  mate concentric(lid.slot.corner[+X + Y], lid_2.c[2]); mate coincident ( base.p , lid_2.q )\n");
  CAD_REQUIRE(g.parsed && g.r.error == E::none && g.r.mates.size() == 4u);
  const auto& v = g.r.mates;
  CAD_CHECK(v[0].kind == m::MateKind::concentric && v[0].a.instance == 0u && v[0].a.face == "mount[1].bore" &&
            v[0].b.instance == 1u && v[0].b.face == "hole[1].bore" && g.t.statements[v[0].stmt].line == 7u);
  CAD_CHECK(sx(g, v[0].a.expr) == sx(g, g.t.exprs[g.t.statements[v[0].stmt].args[0]].children[1]) &&
            v[0].a.expr == g.t.exprs[g.t.statements[v[0].stmt].args[0]].children[1] &&
            v[0].b.expr == g.t.exprs[g.t.statements[v[0].stmt].args[0]].children[2]);
  CAD_CHECK(v[1].kind == m::MateKind::coincident && v[1].a.instance == 2u && v[1].a.face == "stock.bottom" &&
            v[1].b.instance == 0u && v[1].b.face == "top_face.floor" && g.t.statements[v[1].stmt].line == 9u);
  // a face name is spelled without spaces, as `cad names` prints it
  CAD_CHECK(v[2].kind == m::MateKind::concentric && v[2].a.instance == 1u && v[2].a.face == "slot.corner[+X+Y]" &&
            v[2].b.instance == 2u && v[2].b.face == "c[2]" && g.t.statements[v[2].stmt].line == 11u);
  CAD_CHECK(v[3].kind == m::MateKind::coincident && v[3].a.instance == 0u && v[3].a.face == "p" && v[3].b.instance == 2u &&
            v[3].b.face == "q" && v[3].stmt > v[2].stmt);
  for (const m::MateRecord& r : v) CAD_CHECK(g.t.statements[r.stmt].keyword == "mate");
  const Got e = get("  fastener \"x\"\n");
  CAD_CHECK(e.parsed && e.r.error == E::none && e.r.mates.empty() && e.r.stmt == 0u);
}

CAD_TEST(the_form) {
  CAD_CHECK(good("mate concentric(base.a, lid.b)"));
  CAD_CHECK(one("mate", E::bad_form, ""));
  CAD_CHECK(one("mate concentric", E::bad_form, "concentric"));
  CAD_CHECK(one("mate concentric(base.a, lid.b) coincident(base.c, lid.d)", E::bad_form, ""));
  CAD_CHECK(one("mate \"concentric\"", E::bad_form, "\"concentric\""));
  CAD_CHECK(one("mate (base.a, lid.b)", E::bad_form, "(tuple (. base a) (. lid b))"));
  CAD_CHECK(one("mate concentric(base.a)", E::bad_form, "(call concentric (. base a))"));
  CAD_CHECK(one("mate concentric()", E::bad_form, "(call concentric)"));
  CAD_CHECK(one("mate concentric(base.a, lid.b, lid_2.c)", E::bad_form, "(call concentric (. base a) (. lid b) (. lid_2 c))"));
  CAD_CHECK(one("mate concentric(a: base.a, b: lid.b)", E::bad_form, "(call concentric a:(. base a) b:(. lid b))"));
  CAD_CHECK(one("mate concentric(base.a, b: lid.b)", E::bad_form, "(call concentric (. base a) b:(. lid b))"));
  CAD_CHECK(one("mate x.concentric(base.a, lid.b)", E::bad_form, "(call (. x concentric) (. base a) (. lid b))"));
  CAD_CHECK(one("mate concentric(base.a, lid.b) = 1", E::bad_form, ""));
  CAD_CHECK(one("mate concentric(base.a, lid.b) { }", E::bad_form, ""));
}

CAD_TEST(kind_and_references) {
  CAD_CHECK(good("mate coincident(base.a, lid.b)"));
  CAD_CHECK(one("mate tangent(base.a, lid.b)", E::unknown_kind, "tangent"));
  CAD_CHECK(one("mate Concentric(base.a, lid.b)", E::unknown_kind, "Concentric"));
  CAD_CHECK(one("mate concentric_2(base.a, lid.b)", E::unknown_kind, "concentric_2"));
  // a reference is <instance>.<face>
  CAD_CHECK(one("mate concentric(base, lid.b)", E::bad_ref, "base"));
  CAD_CHECK(one("mate concentric(base.a, lid)", E::bad_ref, "lid"));
  CAD_CHECK(one("mate concentric(base[1], lid.b)", E::bad_ref, "([] base 1)"));
  CAD_CHECK(one("mate concentric(5, lid.b)", E::bad_ref, "5"));
  CAD_CHECK(one("mate concentric(\"base.a\", lid.b)", E::unknown_instance, "\"base.a\""));
  CAD_CHECK(one("mate concentric(nobody.a, lid.b)", E::unknown_instance, "(. nobody a)"));
  CAD_CHECK(one("mate concentric(base.a, Lid.b)", E::unknown_instance, "(. Lid b)"));
  CAD_CHECK(one("mate concentric(box.a, lid.b)", E::unknown_instance, "(. box a)"));
  CAD_CHECK(one("mate concentric(base[1].a, lid.b)", E::unknown_instance, "(. ([] base 1) a)"));
  CAD_CHECK(one("mate concentric(lid.a, lid_3.b)", E::unknown_instance, "(. lid_3 b)"));
  CAD_CHECK(one("mate concentric(li.a, base.b)", E::unknown_instance, "(. li a)"));
  // lid and lid_2 are different instances; a mate needs two
  CAD_CHECK(good("mate concentric(lid.a, lid_2.a)"));
  CAD_CHECK(one("mate concentric(lid.a, lid.b)", E::same_instance, "(call concentric (. lid a) (. lid b))"));
  CAD_CHECK(one("mate coincident(base.a, base.a)", E::same_instance, "(call coincident (. base a) (. base a))"));
}

CAD_TEST(the_order_of_the_checks) {
  // within one statement: form, kind, the left reference, the right one, the same instance
  CAD_CHECK(one("mate tangent(nobody, lid)", E::unknown_kind, "tangent"));
  CAD_CHECK(one("mate concentric(nobody, lid)", E::bad_ref, "nobody"));
  CAD_CHECK(one("mate concentric(nobody.a, lid)", E::unknown_instance, "(. nobody a)"));
  CAD_CHECK(one("mate concentric(lid.a, lid)", E::bad_ref, "lid"));
  CAD_CHECK(one("mate concentric(lid.a, nobody.b)", E::unknown_instance, "(. nobody b)"));
  // across statements: the first in file order, and nothing is kept
  const Got g = get("  mate concentric(base.a, lid.b)\n  mate coincident(base.a, base.b)\n  mate tangent(x, y)\n  mate\n");
  CAD_CHECK(g.parsed && g.r.error == E::same_instance && g.r.mates.empty() && g.t.statements[g.r.stmt].line == 8u);
  // no instances at all: every reference is unknown
  const m::MatesResult none = m::collect_mates(g.t, g.t.root, {});
  CAD_CHECK(none.error == E::unknown_instance && none.mates.empty() && g.t.statements[none.stmt].line == 7u);
}
