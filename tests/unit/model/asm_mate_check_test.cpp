// asm_mate_check_test.cpp — acceptance tests for T-338: one mate checked against the placed parts
// (cad/model/asm_mate_check.hpp: named_face and check_mate; SPEC §6.2, D-034).
//
// - named_face: the lowest live face carrying the name, within both the names and the faces;
// - check_mate: a concentric and a coincident mate that hold, each with its gap; the ones that do
//   not, with the reason the face test gives; the kind picks the test; each side uses its own
//   part and its own transform;
// - what cannot be checked: an instance with no part, a face name the part does not have — side A
//   judged completely before side B, and both before the tolerance is looked at.
#include "cad/model/asm_mate_check.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/model/build.hpp"
#include "cad/ops/concentric_faces.hpp"
#include "cad/topo/body.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using cad::math::Transform;
using cad::math::Vec3;
using E = m::MateCheckError;
using F = cad::ops::FaceMateError;

namespace {

m::PartState build(const std::string& src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == m::BuildError::none);
  return r.state;
}

// A block 100 x 60 x 20 with its corner at the origin and a hole of diameter 6, 10 deep, down from
// the top at (50, 30): faces stock.top (z = 20), stock.bottom (z = 0), m.bore (a cylinder about
// the line x = 50, y = 30), m.floor and the four sides.
m::PartState base() {
  return build("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
               "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n"
               "    diameter 6\n    depth 10\n"
               "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n");
}

// A plain block 40 x 30 x 5: stock.top (z = 5), stock.bottom (z = 0).
m::PartState lid() {
  return build("part \"l\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n");
}

// A pin about Z through the origin: pin.side[1] is its cylinder, pin.start the disc at z = 0.
m::PartState pin() {
  return build("part \"s\" {\n  units mm\n  op revolve \"pin\" {\n    axis Z\n"
               "    profile polygon((0, 0), (3, 0), (3, 30), (0, 30))\n  }\n}\n");
}

m::PlacedPart placed(const m::PartState& s, double x, double y, double z) {
  m::PlacedPart p;
  p.body = &s.body;
  p.names = s.names;
  p.at = cad::math::translation(Vec3{x, y, z});
  return p;
}

m::MateRecord mate(m::MateKind kind, std::size_t ia, const char* fa, std::size_t ib, const char* fb) {
  m::MateRecord r;
  r.kind = kind;
  r.a.instance = ia;
  r.a.face = fa;
  r.b.instance = ib;
  r.b.face = fb;
  return r;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

bool is(const m::MateCheck& c, E error, int side, F face) {
  return c.error == error && static_cast<int>(c.side) == side && c.face.error == face;
}

const m::MateKind kCon = m::MateKind::concentric;
const m::MateKind kCoi = m::MateKind::coincident;

}  // namespace

CAD_TEST(the_enum) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_instance) == 1 &&
            static_cast<int>(E::no_face) == 2 && static_cast<int>(E::fails) == 3);
  const m::MateCheck c;
  CAD_CHECK(is(c, E::none, 0, F::none) && c.face.gap == 0.0);
  const m::PlacedPart p;
  CAD_CHECK(p.body == nullptr && p.names.empty());
}

CAD_TEST(named_face_lowest_live) {
  const m::PartState b = base();
  const std::optional<t::FaceId> top = m::named_face(b.body, b.names, "stock.top");
  const std::optional<t::FaceId> bore = m::named_face(b.body, b.names, "m.bore");
  CAD_REQUIRE(top.has_value() && bore.has_value());
  CAD_CHECK(b.names[top->index] == "stock.top" && b.names[bore->index] == "m.bore");
  CAD_CHECK(!m::named_face(b.body, b.names, "m.bor").has_value());
  CAD_CHECK(!m::named_face(b.body, b.names, "m.bore ").has_value());
  CAD_CHECK(!m::named_face(b.body, b.names, "").has_value());

  // Names of the caller's own: the lowest index wins, a dead face is passed over, and the scan
  // ends at the shorter of the names and the faces.
  m::PartState s = lid();
  CAD_REQUIRE(s.body.faces.size() == 6u);
  std::vector<std::string> names = {"a", "x", "x", "b", "x", "c"};
  CAD_CHECK(m::named_face(s.body, names, "x")->index == 1u);
  s.body.faces[1].alive = false;
  CAD_CHECK(m::named_face(s.body, names, "x")->index == 2u);
  s.body.faces[2].alive = false;
  s.body.faces[4].alive = false;
  CAD_CHECK(!m::named_face(s.body, names, "x").has_value());
  CAD_CHECK(m::named_face(s.body, names, "c")->index == 5u);
  const std::vector<std::string> few = {"a", "b"};
  CAD_CHECK(m::named_face(s.body, few, "a")->index == 0u && !m::named_face(s.body, few, "c").has_value());
  const std::vector<std::string> many = {"a", "b", "c", "d", "e", "f", "g", "h"};
  CAD_CHECK(m::named_face(s.body, many, "f")->index == 5u);
  CAD_CHECK(!m::named_face(s.body, many, "g").has_value() && !m::named_face(s.body, many, "h").has_value());
}

CAD_TEST(concentric) {
  const m::PartState b = base();
  const m::PartState p = pin();
  const m::MateRecord r = mate(kCon, 0, "m.bore", 1, "pin.side[1]");

  const std::vector<m::PlacedPart> on = {placed(b, 0, 0, 0), placed(p, 50, 30, 0)};
  const m::MateCheck c = m::check_mate(r, on, 1e-6);
  CAD_CHECK(is(c, E::none, 0, F::none) && near(c.face.gap, 0.0));

  // The pin 0.3 mm off in x: the mate fails, and says by how much.
  const std::vector<m::PlacedPart> off = {placed(b, 0, 0, 0), placed(p, 50.3, 30, 0)};
  const m::MateCheck d = m::check_mate(r, off, 1e-6);
  CAD_CHECK(is(d, E::fails, 0, F::apart) && near(d.face.gap, 0.3));
  // The tolerance is the caller's: within 0.5 mm the same placement passes, the gap still given.
  const m::MateCheck e = m::check_mate(r, off, 0.5);
  CAD_CHECK(is(e, E::none, 0, F::none) && near(e.face.gap, 0.3));

  // Each side has its own transform: moving the block instead moves the gap the same way.
  const std::vector<m::PlacedPart> moved = {placed(b, 0, 0.25, 0), placed(p, 50, 30, 0)};
  const m::MateCheck g = m::check_mate(r, moved, 1e-6);
  CAD_CHECK(is(g, E::fails, 0, F::apart) && near(g.face.gap, 0.25));
  // And the sides may come in either order of instances.
  const std::vector<m::PlacedPart> swapped = {placed(p, 50, 30, 0), placed(b, 0, 0, 0)};
  CAD_CHECK(is(m::check_mate(mate(kCon, 1, "m.bore", 0, "pin.side[1]"), swapped, 1e-6), E::none, 0, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCon, 0, "pin.side[1]", 1, "m.bore"), swapped, 1e-6), E::none, 0, F::none));
}

CAD_TEST(coincident) {
  const m::PartState b = base();
  const m::PartState s = lid();
  const m::MateRecord r = mate(kCoi, 0, "stock.top", 1, "stock.bottom");

  const std::vector<m::PlacedPart> on = {placed(b, 0, 0, 0), placed(s, 10, 10, 20)};
  const m::MateCheck c = m::check_mate(r, on, 1e-6);
  CAD_CHECK(is(c, E::none, 0, F::none) && near(c.face.gap, 0.0));

  const std::vector<m::PlacedPart> high = {placed(b, 0, 0, 0), placed(s, 10, 10, 20.5)};
  const m::MateCheck d = m::check_mate(r, high, 1e-6);
  CAD_CHECK(is(d, E::fails, 0, F::apart) && near(d.face.gap, 0.5));

  // Two tops level with each other look the same way: not coincident.
  const std::vector<m::PlacedPart> level = {placed(b, 0, 0, 0), placed(s, 10, 10, 15)};
  const m::MateCheck e = m::check_mate(mate(kCoi, 0, "stock.top", 1, "stock.top"), level, 1e-6);
  CAD_CHECK(is(e, E::fails, 0, F::same_way) && e.face.gap == 0.0);
}

CAD_TEST(the_kind_picks_the_test) {
  const m::PartState b = base();
  const m::PartState s = lid();
  const m::PartState p = pin();
  const std::vector<m::PlacedPart> all = {placed(b, 0, 0, 0), placed(s, 10, 10, 20), placed(p, 50, 30, 0)};
  // Plane faces that are coincident are not concentric, and the other way round.
  CAD_CHECK(is(m::check_mate(mate(kCon, 0, "stock.top", 1, "stock.bottom"), all, 1e-6), E::fails, 0, F::wrong_surface));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "m.bore", 2, "pin.side[1]"), all, 1e-6), E::fails, 0, F::wrong_surface));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.top", 1, "stock.bottom"), all, 1e-6), E::none, 0, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCon, 0, "m.bore", 2, "pin.side[1]"), all, 1e-6), E::none, 0, F::none));
}

CAD_TEST(what_cannot_be_checked) {
  const m::PartState b = base();
  const m::PartState s = lid();
  std::vector<m::PlacedPart> two = {placed(b, 0, 0, 0), placed(s, 10, 10, 20)};

  // A face name the part does not have.
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.tip", 1, "stock.bottom"), two, 1e-6), E::no_face, 1, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.top", 1, "m.bore"), two, 1e-6), E::no_face, 2, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "nope", 1, "nope"), two, 1e-6), E::no_face, 1, F::none));
  // The name is looked up in the side's own part: the lid has no bore, the block has.
  CAD_CHECK(is(m::check_mate(mate(kCon, 1, "m.bore", 0, "m.bore"), two, 1e-6), E::no_face, 1, F::none));

  // An instance that is not there, or has no part.
  CAD_CHECK(is(m::check_mate(mate(kCoi, 2, "stock.top", 1, "stock.bottom"), two, 1e-6), E::bad_instance, 1, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.top", 2, "stock.bottom"), two, 1e-6), E::bad_instance, 2, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.top", 1, "stock.bottom"), {}, 1e-6), E::bad_instance, 1, F::none));
  // Side A is judged completely before side B: its missing face comes before B's missing instance.
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "nope", 7, "stock.bottom"), two, 1e-6), E::no_face, 1, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 7, "nope", 0, "nope"), two, 1e-6), E::bad_instance, 1, F::none));
  two[1].body = nullptr;
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.top", 1, "stock.bottom"), two, 1e-6), E::bad_instance, 2, F::none));
  CAD_CHECK(is(m::check_mate(mate(kCoi, 1, "stock.top", 0, "stock.bottom"), two, 1e-6), E::bad_instance, 1, F::none));
}

CAD_TEST(the_tolerance_is_the_face_tests) {
  const m::PartState b = base();
  const m::PartState s = lid();
  const std::vector<m::PlacedPart> two = {placed(b, 0, 0, 0), placed(s, 10, 10, 20)};
  // A tolerance the face test refuses is its answer, carried as a failure...
  const m::MateCheck c = m::check_mate(mate(kCoi, 0, "stock.top", 1, "stock.bottom"), two, 0.0);
  CAD_CHECK(is(c, E::fails, 0, F::bad_tol) && c.face.gap == 0.0);
  // ...but the names are looked up first.
  CAD_CHECK(is(m::check_mate(mate(kCoi, 0, "stock.top", 1, "nope"), two, 0.0), E::no_face, 2, F::none));
}
