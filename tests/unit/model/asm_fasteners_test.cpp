// asm_fasteners_test.cpp — acceptance tests for T-333: collect_fasteners in
// cad/model/asm_fasteners.hpp (SPEC §6.5, D-035).
//
// - `fastener "<designation>" "<name>" into <instance>.<face>` statements in file order: the
//   designation as written, the name, the instance and the face name it goes into;
// - errors with the statement: bad form, bad designation, bad name, duplicate (among fasteners and
//   against instances), bad reference, unknown instance; the order of the checks; first error in
//   file order; fasteners empty on error.
#include "cad/model/asm_fasteners.hpp"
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
using E = m::FastenersError;

namespace {

struct Got {
  l::SyntaxTree t;
  m::FastenersResult r;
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
  g.r = m::collect_fasteners(g.t, g.t.root, in.instances);
  return g;
}

E one(std::string_view stmt) {
  const Got g = get("  " + std::string(stmt) + "\n");
  if (!g.parsed) return static_cast<E>(99);
  if (g.r.error == E::none && (g.r.fasteners.size() != 1 || g.r.stmt != 0)) return static_cast<E>(98);
  if (g.r.error != E::none && (!g.r.fasteners.empty() || g.t.statements[g.r.stmt].line != 7u ||
                               g.t.statements[g.r.stmt].keyword != "fastener"))
    return static_cast<E>(97);
  return g.r.error;
}

bool fails(std::string_view body, E e, std::uint32_t line) {
  const Got g = get(body);
  return g.parsed && g.r.error == e && g.r.fasteners.empty() && g.t.statements[g.r.stmt].line == line &&
         g.t.statements[g.r.stmt].keyword == "fastener";
}

}  // namespace

CAD_TEST(the_enum) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_form) == 1 && static_cast<int>(E::bad_designation) == 2 &&
            static_cast<int>(E::bad_name) == 3 && static_cast<int>(E::duplicate) == 4 && static_cast<int>(E::bad_ref) == 5 &&
            static_cast<int>(E::unknown_instance) == 6);
}

CAD_TEST(fasteners_in_file_order) {
  const Got g = get("  fastener \"ISO 4762 M5x12\" \"screw_1\" into base.mount[1].bore\n"
                    "  mate concentric(base.a, lid.b)\n"
                    "  fastener \"ISO 4762 M5x12\" \"screw_2\" into base.mount[2].bore\n"
                    "  group { fastener \"x\" \"inner\" into lid.a }\n"
                    "  fastener \"DIN 912  M3 x 8 \" \"s\" into lid_2.slot.corner[+X + Y]; fastener \"pin\" \"p\" into lid.h\n");
  CAD_REQUIRE(g.parsed && g.r.error == E::none && g.r.fasteners.size() == 4u);
  const auto& v = g.r.fasteners;
  CAD_CHECK(v[0].designation == "ISO 4762 M5x12" && v[0].name == "screw_1" && v[0].instance == 0u &&
            v[0].face == "mount[1].bore" && g.t.statements[v[0].stmt].line == 7u &&
            v[0].expr == g.t.statements[v[0].stmt].args[3]);
  CAD_CHECK(v[1].designation == "ISO 4762 M5x12" && v[1].name == "screw_2" && v[1].instance == 0u &&
            v[1].face == "mount[2].bore" && g.t.statements[v[1].stmt].line == 9u);
  // the designation is kept exactly as written; the face name has no spaces
  CAD_CHECK(v[2].designation == "DIN 912  M3 x 8 " && v[2].name == "s" && v[2].instance == 2u &&
            v[2].face == "slot.corner[+X+Y]" && g.t.statements[v[2].stmt].line == 11u);
  CAD_CHECK(v[3].designation == "pin" && v[3].name == "p" && v[3].instance == 1u && v[3].face == "h" &&
            v[3].stmt > v[2].stmt && v[3].expr == g.t.statements[v[3].stmt].args[3]);
  for (const m::FastenerRecord& r : v) CAD_CHECK(g.t.statements[r.stmt].keyword == "fastener");
  const Got e = get("  mate concentric(base.a, lid.b)\n");
  CAD_CHECK(e.parsed && e.r.error == E::none && e.r.fasteners.empty() && e.r.stmt == 0u);
}

CAD_TEST(the_form) {
  CAD_CHECK(one("fastener \"M5\" \"s\" into base.a") == E::none);
  CAD_CHECK(one("fastener") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\"") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\"") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" into") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" into base.a lid.b") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" into(base.a)") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" into -base.a") == E::bad_form);
  CAD_CHECK(one("fastener M5 \"s\" into base.a") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" s into base.a") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" in base.a") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" Into base.a") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" \"into\" base.a") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" into base.a = 1") == E::bad_form);
  CAD_CHECK(one("fastener \"M5\" \"s\" into base.a { }") == E::bad_form);
}

CAD_TEST(designation_name_and_reference) {
  CAD_CHECK(one("fastener \"\" \"s\" into base.a") == E::bad_designation);
  CAD_CHECK(one("fastener \"   \" \"s\" into base.a") == E::bad_designation);
  CAD_CHECK(one("fastener \" M5\" \"s\" into base.a") == E::none);
  CAD_CHECK(one("fastener \"M5\" \"\" into base.a") == E::bad_name);
  CAD_CHECK(one("fastener \"M5\" \"Screw\" into base.a") == E::bad_name);
  CAD_CHECK(one("fastener \"M5\" \"screw[1]\" into base.a") == E::bad_name);
  CAD_CHECK(one("fastener \"M5\" \"1s\" into base.a") == E::bad_name);
  // a fastener's name is in the same space as the instances' names
  CAD_CHECK(one("fastener \"M5\" \"lid\" into base.a") == E::duplicate);
  CAD_CHECK(one("fastener \"M5\" \"lid_2\" into base.a") == E::duplicate);
  CAD_CHECK(one("fastener \"M5\" \"lid_3\" into base.a") == E::none);
  CAD_CHECK(one("fastener \"M5\" \"box\" into base.a") == E::none);
  CAD_CHECK(fails("  fastener \"M5\" \"s\" into base.a\n  fastener \"M5\" \"t\" into base.a\n  fastener \"M6\" \"s\" into lid.b\n",
                  E::duplicate, 9));
  // the reference is <instance>.<face>
  CAD_CHECK(one("fastener \"M5\" \"s\" into base") == E::bad_ref);
  CAD_CHECK(one("fastener \"M5\" \"s\" into base[1]") == E::bad_ref);
  CAD_CHECK(one("fastener \"M5\" \"s\" into 5") == E::bad_ref);
  CAD_CHECK(one("fastener \"M5\" \"s\" into nobody.a") == E::unknown_instance);
  CAD_CHECK(one("fastener \"M5\" \"s\" into li.a") == E::unknown_instance);
  CAD_CHECK(one("fastener \"M5\" \"s\" into lid_23.a") == E::unknown_instance);
  CAD_CHECK(one("fastener \"M5\" \"s\" into box.a") == E::unknown_instance);
  CAD_CHECK(one("fastener \"M5\" \"s\" into base[1].a") == E::unknown_instance);
  CAD_CHECK(one("fastener \"M5\" \"s\" into \"base.a\"") == E::unknown_instance);
  // a fastener does not go into another fastener
  CAD_CHECK(fails("  fastener \"M5\" \"s\" into base.a\n  fastener \"nut\" \"n\" into s.thread\n", E::unknown_instance, 8));
}

CAD_TEST(the_order_of_the_checks) {
  // within one statement: form, designation, name, duplicate, reference, instance
  CAD_CHECK(one("fastener \"\" \"S\" in nobody") == E::bad_form);
  CAD_CHECK(one("fastener \"\" \"S\" into nobody") == E::bad_designation);
  CAD_CHECK(one("fastener \"M5\" \"S\" into nobody") == E::bad_name);
  CAD_CHECK(one("fastener \"M5\" \"lid\" into nobody") == E::duplicate);
  CAD_CHECK(one("fastener \"M5\" \"s\" into nobody") == E::bad_ref);
  CAD_CHECK(one("fastener \"M5\" \"s\" into nobody.a") == E::unknown_instance);
  // across statements: the first in file order, and nothing is kept
  CAD_CHECK(fails("  fastener \"M5\" \"s\" into base.a\n  fastener \"M5\" \"t\" into base\n  fastener \"\" \"u\" into base.a\n  fastener\n",
                  E::bad_ref, 8));
  // no instances at all
  const Got g = get("  fastener \"M5\" \"lid\" into base.a\n");
  CAD_REQUIRE(g.parsed);
  const m::FastenersResult none = m::collect_fasteners(g.t, g.t.root, {});
  CAD_CHECK(none.error == E::unknown_instance && none.fasteners.empty());
}
