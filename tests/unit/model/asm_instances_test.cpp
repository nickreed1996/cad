// asm_instances_test.cpp — acceptance tests for T-325: collect_instances in
// cad/model/asm_instances.hpp (D-032).
//
// - `instance <part> "<name>" at(x, y, z) [rotate(<axis>, <angle>)]` statements in file order: the
//   use they refer to, the three position expressions, the axis and the angle expression;
// - errors with the statement: bad form, unknown part, bad name, duplicate, bad at, bad rotate; the
//   order of the checks; first error in file order; instances empty on error.
#include "cad/model/asm_instances.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_uses.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::InstancesError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

// An assembly that uses `bracket` (line 2) and `lid` (line 3); `body` starts at line 4.
std::string asmb(std::string_view body) {
  return "assembly \"a\" {\n  use part bracket from \"b.part\"\n  use part lid from \"l.part\"\n" + std::string(body) +
         "}\n";
}

struct Got {
  l::SyntaxTree t;
  m::InstancesResult r;
  bool parsed = false;
};

Got get(std::string_view body) {
  Got g;
  g.t = parse(asmb(body));
  if (g.t.statements.empty()) return g;
  const m::UsesResult u = m::collect_uses(g.t, g.t.root);
  if (u.error != m::UsesError::none || u.uses.size() != 2) return g;
  g.parsed = true;
  g.r = m::collect_instances(g.t, g.t.root, u.uses);
  return g;
}

bool fails(std::string_view body, E e, std::uint32_t line) {
  const Got g = get(body);
  return g.parsed && g.r.error == e && g.r.instances.empty() && g.t.statements[g.r.stmt].line == line &&
         g.t.statements[g.r.stmt].keyword == "instance";
}

E one(std::string_view stmt) {
  const Got g = get("  " + std::string(stmt) + "\n");
  if (!g.parsed) return static_cast<E>(99);
  if (g.r.error == E::none && (g.r.instances.size() != 1 || g.r.stmt != 0)) return static_cast<E>(98);
  if (g.r.error != E::none && (!g.r.instances.empty() || g.t.statements[g.r.stmt].line != 4)) return static_cast<E>(97);
  return g.r.error;
}

std::string sx(const Got& g, l::ExprId e) { return l::to_sexpr(g.t.exprs, e); }

}  // namespace

CAD_TEST(the_enum) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_form) == 1 && static_cast<int>(E::unknown_part) == 2 &&
            static_cast<int>(E::bad_name) == 3 && static_cast<int>(E::duplicate) == 4 && static_cast<int>(E::bad_at) == 5 &&
            static_cast<int>(E::bad_rotate) == 6);
}

CAD_TEST(instances_in_file_order) {
  const Got g = get("  instance bracket \"left\" at(0, 0, 0)\n"
                    "  mate concentric(left.a, right.a)\n"
                    "  instance lid \"top_1\" at(1mm, 2 * 3, -4) rotate(Y, -90deg)\n"
                    "  group { instance lid \"inner\" at(0, 0, 0) }\n"
                    "  instance bracket \"right\" at (200, w, 0) rotate (Z, 180deg); instance lid \"c\" at(7, 8, 9) rotate(X, a + b)\n");
  CAD_REQUIRE(g.parsed && g.r.error == E::none && g.r.instances.size() == 4u);
  const auto& v = g.r.instances;
  CAD_CHECK(v[0].name == "left" && v[0].use == 0u && !v[0].has_rotate && g.t.statements[v[0].stmt].line == 4u);
  CAD_CHECK(sx(g, v[0].at[0]) == "0" && sx(g, v[0].at[1]) == "0" && sx(g, v[0].at[2]) == "0");
  CAD_CHECK(v[1].name == "top_1" && v[1].use == 1u && v[1].has_rotate && v[1].axis == 1u &&
            g.t.statements[v[1].stmt].line == 6u);
  CAD_CHECK(sx(g, v[1].at[0]) == "1mm" && sx(g, v[1].at[1]) == "(* 2 3)" && sx(g, v[1].at[2]) == "(- 4)" &&
            sx(g, v[1].angle) == "(- 90deg)");
  CAD_CHECK(v[2].name == "right" && v[2].use == 0u && v[2].has_rotate && v[2].axis == 2u &&
            g.t.statements[v[2].stmt].line == 8u);
  CAD_CHECK(sx(g, v[2].at[0]) == "200" && sx(g, v[2].at[1]) == "w" && sx(g, v[2].at[2]) == "0" &&
            sx(g, v[2].angle) == "180deg");
  CAD_CHECK(v[3].name == "c" && v[3].use == 1u && v[3].has_rotate && v[3].axis == 0u && v[3].stmt > v[2].stmt);
  CAD_CHECK(sx(g, v[3].at[0]) == "7" && sx(g, v[3].at[1]) == "8" && sx(g, v[3].at[2]) == "9" &&
            sx(g, v[3].angle) == "(+ a b)");
  for (const m::InstanceRecord& r : v) CAD_CHECK(g.t.statements[r.stmt].keyword == "instance");
  // a nested block can be asked for its own; no uses at all means every part is unknown
  const m::UsesResult u = m::collect_uses(g.t, g.t.root);
  for (l::StmtId i = 0; i < g.t.statements.size(); ++i) {
    if (g.t.statements[i].keyword != "group") continue;
    const m::InstancesResult in = m::collect_instances(g.t, i, u.uses);
    CAD_CHECK(in.error == E::none && in.instances.size() == 1u && in.instances[0].name == "inner" &&
              in.instances[0].use == 1u);
    const m::InstancesResult none = m::collect_instances(g.t, i, {});
    CAD_CHECK(none.error == E::unknown_part && none.instances.empty());
  }
  const Got e = get("  mate x\n");
  CAD_CHECK(e.parsed && e.r.error == E::none && e.r.instances.empty() && e.r.stmt == 0u);
}

CAD_TEST(the_form) {
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0)") == E::none);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Z, 1deg)") == E::none);
  CAD_CHECK(one("instance") == E::bad_form);
  CAD_CHECK(one("instance lid") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\"") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Z, 1deg) rotate(X, 1deg)") == E::bad_form);
  CAD_CHECK(one("instance \"lid\" \"a\" at(0, 0, 0)") == E::bad_form);
  CAD_CHECK(one("instance lid.x \"a\" at(0, 0, 0)") == E::bad_form);
  CAD_CHECK(one("instance lid a at(0, 0, 0)") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" (0, 0, 0)") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) (Z, 1deg)") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate Z 180deg") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate Z -90deg") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) = 1") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) { }") == E::bad_form);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Z, 1deg) { }") == E::bad_form);
}

CAD_TEST(part_and_name) {
  CAD_CHECK(one("instance cover \"a\" at(0, 0, 0)") == E::unknown_part);
  CAD_CHECK(one("instance Lid \"a\" at(0, 0, 0)") == E::unknown_part);
  CAD_CHECK(one("instance part \"a\" at(0, 0, 0)") == E::unknown_part);
  CAD_CHECK(one("instance lid \"\" at(0, 0, 0)") == E::bad_name);
  CAD_CHECK(one("instance lid \"A\" at(0, 0, 0)") == E::bad_name);
  CAD_CHECK(one("instance lid \"a b\" at(0, 0, 0)") == E::bad_name);
  CAD_CHECK(one("instance lid \"1a\" at(0, 0, 0)") == E::bad_name);
  CAD_CHECK(one("instance lid \"a.b\" at(0, 0, 0)") == E::bad_name);
  // an instance may have the name of a part; two instances may not share one, whatever their parts
  CAD_CHECK(one("instance lid \"lid\" at(0, 0, 0)") == E::none);
  CAD_CHECK(one("instance lid \"bracket\" at(0, 0, 0)") == E::none);
  CAD_CHECK(fails("  instance lid \"a\" at(0, 0, 0)\n  instance lid \"b\" at(0, 0, 0)\n  instance bracket \"a\" at(1, 0, 0)\n",
                  E::duplicate, 6));
}

CAD_TEST(at_and_rotate) {
  CAD_CHECK(one("instance lid \"a\" to(0, 0, 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" At(0, 0, 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at(0, 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0, 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at()") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at(x: 0, y: 0, z: 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, z: 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" m.at(0, 0, 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" rotate(Z, 1deg)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" rotate(Z, 1deg) at(0, 0, 0)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) at(0, 0, 0)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) turn(Z, 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Z)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Z, 1deg, 2deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(1deg, Z)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(z, 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(W, 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(+Z, 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(\"Z\", 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(axis: Z, angle: 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Z, angle: 1deg)") == E::bad_rotate);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(X, 1deg)") == E::none);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) rotate(Y, 1deg)") == E::none);
}

CAD_TEST(the_order_of_the_checks) {
  // within one statement: form, part, name, duplicate, at, rotate
  CAD_CHECK(one("instance nope \"A\" to(0) turn(1) x") == E::bad_form);
  CAD_CHECK(one("instance nope \"A\" to(0) turn(1)") == E::unknown_part);
  CAD_CHECK(one("instance lid \"A\" to(0) turn(1)") == E::bad_name);
  CAD_CHECK(fails("  instance lid \"a\" at(0, 0, 0)\n  instance lid \"a\" to(0) turn(1)\n", E::duplicate, 5));
  CAD_CHECK(one("instance lid \"a\" to(0) turn(1)") == E::bad_at);
  CAD_CHECK(one("instance lid \"a\" at(0, 0, 0) turn(1)") == E::bad_rotate);
  // across statements: the first in file order, and nothing is kept
  CAD_CHECK(fails("  instance lid \"a\" at(0, 0, 0)\n  instance lid \"b\" at(0)\n  instance nope \"c\" at(0, 0, 0)\n  instance\n",
                  E::bad_at, 5));
  CAD_CHECK(fails("  instance\n  instance lid \"b\" at(0)\n", E::bad_form, 4));
}
