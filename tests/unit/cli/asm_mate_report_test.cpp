// asm_mate_report_test.cpp — acceptance tests for T-339: the text that reports an assembly's mates
// (cad/cli/asm_mate_report.hpp: mate_text, mate_reason, mate_line, mates_report; SPEC §6.2, D-034,
// D-037).
//
// - mate_text: the mate as one would write it, from the record;
// - mate_reason: one short reason per way a mate can fail, naming the side at fault;
// - mate_line: "ok   " or "FAIL ", the place of the mate statement, the mate, the reason;
// - mates_report: the failing lines (every line with all), then the count line.
#include "cad/cli/asm_mate_report.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/cli/check_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_mate_check.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/ops/concentric_faces.hpp"

namespace c = cad::cli;
namespace m = cad::model;
using E = m::MateCheckError;
using F = cad::ops::FaceMateError;

namespace {

const char* kAsm =
    "assembly \"e\" {\n"                                           // 1
    "  use part box from \"box.part\"\n"                           // 2
    "  use part cover from \"cover.part\"\n"                       // 3
    "  instance box \"base\" at(0, 0, 0)\n"                        // 4
    "  instance cover \"lid\" at(0, 0, 20)\n"                      // 5
    "  mate concentric(base.mount[1].bore, lid.hole[1].bore)\n"    // 6
    "    mate coincident(lid.stock.bottom, base.stock.top)\n"      // 7
    "  mate concentric(base.m.bore, lid.pin.side[1])\n"            // 8
    "}\n";

struct Asm {
  cad::lang::SyntaxTree tree;
  std::vector<m::InstanceRecord> instances;
  std::vector<m::MateRecord> mates;
};

Asm read() {
  Asm a;
  std::string err;
  CAD_REQUIRE(c::detail::parse_text(kAsm, "e.asm", a.tree, err));
  const m::UsesResult u = m::collect_uses(a.tree, a.tree.root);
  m::InstancesResult in = m::collect_instances(a.tree, a.tree.root, u.uses);
  m::MatesResult mr = m::collect_mates(a.tree, a.tree.root, in.instances);
  CAD_REQUIRE(mr.error == m::MatesError::none && mr.mates.size() == 3u);
  a.instances = in.instances;
  a.mates = mr.mates;
  return a;
}

m::MateCheck check(E error, int side = 0, F face = F::none, double gap = 0.0) {
  m::MateCheck k;
  k.error = error;
  k.side = static_cast<std::uint8_t>(side);
  k.face.error = face;
  k.face.gap = gap;
  return k;
}

}  // namespace

CAD_TEST(the_mate_as_written) {
  const Asm a = read();
  CAD_CHECK(c::mate_text(a.mates[0], a.instances) == "concentric(base.mount[1].bore, lid.hole[1].bore)");
  CAD_CHECK(c::mate_text(a.mates[1], a.instances) == "coincident(lid.stock.bottom, base.stock.top)");
  // An instance index with no instance is written `?`, never read out of range.
  m::MateRecord r = a.mates[1];
  r.b.instance = 2;
  CAD_CHECK(c::mate_text(r, a.instances) == "coincident(lid.stock.bottom, ?.stock.top)");
  r.a.instance = 99;
  CAD_CHECK(c::mate_text(r, {}) == "coincident(?.stock.bottom, ?.stock.top)");
}

CAD_TEST(the_reasons) {
  const Asm a = read();
  const m::MateRecord& con = a.mates[0];
  const m::MateRecord& coi = a.mates[1];
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::none)) == "");
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::none, 0, F::none, 0.25)) == "");

  // The side at fault is named: 1 is the first reference, 2 the second.
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::no_face, 1)) == "base has no face mount[1].bore");
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::no_face, 2)) == "lid has no face hole[1].bore");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::no_face, 1)) == "lid has no face stock.bottom");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::bad_instance, 1)) == "lid has no part");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::bad_instance, 2)) == "base has no part");
  m::MateRecord r = coi;
  r.b.instance = 5;
  CAD_CHECK(c::mate_reason(r, a.instances, check(E::bad_instance, 2)) == "? has no part");

  // What the face test answered. The gap has six decimals at most: a mate can be off by a hair.
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::fails, 0, F::apart, 0.3)) == "0.3 mm apart");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::apart, 12.0)) == "12 mm apart");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::apart, 0.0000125)) == "0.000013 mm apart" ||
            c::mate_reason(coi, a.instances, check(E::fails, 0, F::apart, 0.0000125)) == "0.000012 mm apart");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::apart, 0.002)) == "0.002 mm apart");
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::fails, 0, F::wrong_surface)) == "needs two round faces");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::wrong_surface)) == "needs two plane faces");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::same_way)) == "the faces look the same way");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::bad_tol)) == "bad tolerance");
  CAD_CHECK(c::mate_reason(coi, a.instances, check(E::fails, 0, F::bad_face)) == "bad face");
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::fails, 0, F::bad_transform)) == "bad placement");
  // A failure the face test gives no reason for still says something.
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::fails, 0, F::none)) == "fails");
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::fails, 0, static_cast<F>(200))) == "fails");
  // The face answer is only read for `fails`.
  CAD_CHECK(c::mate_reason(con, a.instances, check(E::no_face, 2, F::apart, 3.0)) == "lid has no face hole[1].bore");
}

CAD_TEST(one_line) {
  const Asm a = read();
  CAD_CHECK(c::mate_line(a.tree, "e.asm", a.mates[0], a.instances, check(E::none)) ==
            "ok   e.asm:6:3: concentric(base.mount[1].bore, lid.hole[1].bore)\n");
  CAD_CHECK(c::mate_line(a.tree, "work/e.asm", a.mates[1], a.instances, check(E::fails, 0, F::apart, 0.5)) ==
            "FAIL work/e.asm:7:5: coincident(lid.stock.bottom, base.stock.top): 0.5 mm apart\n");
  CAD_CHECK(c::mate_line(a.tree, "e.asm", a.mates[2], a.instances, check(E::no_face, 2)) ==
            "FAIL e.asm:8:3: concentric(base.m.bore, lid.pin.side[1]): lid has no face pin.side[1]\n");
  // A mate that holds has no reason, whatever gap it holds with.
  CAD_CHECK(c::mate_line(a.tree, "e.asm", a.mates[1], a.instances, check(E::none, 0, F::none, 0.0000004)) ==
            "ok   e.asm:7:5: coincident(lid.stock.bottom, base.stock.top)\n");
}

CAD_TEST(the_report) {
  const Asm a = read();
  const std::vector<m::MateCheck> mixed = {check(E::none), check(E::fails, 0, F::apart, 0.5), check(E::no_face, 2)};
  const std::string fail7 = "FAIL e.asm:7:5: coincident(lid.stock.bottom, base.stock.top): 0.5 mm apart\n";
  const std::string fail8 = "FAIL e.asm:8:3: concentric(base.m.bore, lid.pin.side[1]): lid has no face pin.side[1]\n";
  const std::string ok6 = "ok   e.asm:6:3: concentric(base.mount[1].bore, lid.hole[1].bore)\n";
  CAD_CHECK(c::mates_report(a.tree, "e.asm", a.mates, a.instances, mixed, false) ==
            fail7 + fail8 + "3 mates checked, 2 failed\n");
  CAD_CHECK(c::mates_report(a.tree, "e.asm", a.mates, a.instances, mixed, true) ==
            ok6 + fail7 + fail8 + "3 mates checked, 2 failed\n");

  const std::vector<m::MateCheck> good = {check(E::none), check(E::none), check(E::none)};
  CAD_CHECK(c::mates_report(a.tree, "e.asm", a.mates, a.instances, good, false) == "3 mates checked, 0 failed\n");

  // One mate is "1 mate"; none is "0 mates".
  const std::vector<m::MateRecord> one = {a.mates[0]};
  const std::vector<m::MateCheck> one_ok = {check(E::none)};
  const std::vector<m::MateCheck> one_bad = {check(E::fails, 0, F::same_way)};
  CAD_CHECK(c::mates_report(a.tree, "e.asm", one, a.instances, one_ok, true) == ok6 + "1 mate checked, 0 failed\n");
  CAD_CHECK(c::mates_report(a.tree, "e.asm", one, a.instances, one_bad, false) ==
            "FAIL e.asm:6:3: concentric(base.mount[1].bore, lid.hole[1].bore): the faces look the same way\n"
            "1 mate checked, 1 failed\n");
  CAD_CHECK(c::mates_report(a.tree, "e.asm", {}, a.instances, {}, true) == "0 mates checked, 0 failed\n");
}
