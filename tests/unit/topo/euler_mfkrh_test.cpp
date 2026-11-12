// euler_mfkrh_test.cpp — acceptance tests for T-088: the inverse Euler operator mfkrh in
// cad/topo/euler_inverse.hpp (take a hole loop out of its face and make it the only loop of a new
// face in the same shell; the inverse of kfmrh).
//
// - kfmrh then mfkrh on the cube: the whole body exactly as expected (the killed face stays dead, a
//   new face with no surface at the end of the records and of the shell's face list, the loop moved
//   back), valid, V - E + 2F - L back to 2;
// - a face with two holes: taking out the middle loop and the last loop of its list, in both orders;
// - mfkrh and kfmrh alternated many times: valid after every step;
// - a failed precondition returns nullopt and leaves the body exactly as it was: out of range, dead,
//   a face's outer loop, a dead hole loop.
#include "cad/topo/euler_inverse.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace t = cad::topo;
using Ring = std::vector<std::uint32_t>;

namespace {

const double kTol = 1e-7;

// Every field of every record, as text (doubles as hex floats): equal text means equal bodies.
std::string dump(const t::Body& b) {
  std::string s;
  char buf[256];
  auto h = [](std::uint32_t i) { return std::to_string(static_cast<long long>(i == t::kInvalidIndex ? -1 : static_cast<long long>(i))); };
  std::snprintf(buf, sizeof buf, "tol %a first_lump %s\n", b.tol, h(b.first_lump.index).c_str());
  s += buf;
  for (const auto& r : b.lumps) s += "L " + h(r.first_shell.index) + " " + h(r.next.index) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.shells)
    s += "S " + h(r.lump.index) + " " + h(r.first_face.index) + " " + h(r.next.index) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.faces)
    s += "F " + std::to_string(static_cast<int>(r.surface.kind)) + " " + h(r.surface.index) + " " + std::to_string(r.reversed) +
         " " + h(r.shell.index) + " " + h(r.first_loop.index) + " " + h(r.next.index) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.loops)
    s += "O " + h(r.face.index) + " " + h(r.first.index) + " " + h(r.vertex.index) + " " + h(r.next.index) + " " +
         std::to_string(r.alive) + "\n";
  for (const auto& r : b.coedges)
    s += "C " + h(r.edge.index) + " " + h(r.loop.index) + " " + h(r.next.index) + " " + h(r.prev.index) + " " +
         h(r.partner.index) + " " + std::to_string(r.reversed) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.edges) {
    std::snprintf(buf, sizeof buf, "E %d %s %a %a %s %s %s %a %d\n", static_cast<int>(r.curve.kind), h(r.curve.index).c_str(), r.t0,
                  r.t1, h(r.v0.index).c_str(), h(r.v1.index).c_str(), h(r.coedge.index).c_str(), r.tol, r.alive ? 1 : 0);
    s += buf;
  }
  for (const auto& r : b.vertices) {
    std::snprintf(buf, sizeof buf, "V %a %a %a %a %d\n", r.point.x, r.point.y, r.point.z, r.tol, r.alive ? 1 : 0);
    s += buf;
  }
  return s;
}

bool valid(const t::Body& b) {
  const std::vector<t::Defect> d = t::check_topology(b);
  if (!d.empty()) std::printf("  %zu defects, first code %d kind %d index %u\n", d.size(), static_cast<int>(d[0].code),
                              static_cast<int>(d[0].kind), d[0].index);
  return d.empty();
}

// V - E + 2F - L over the live entities (one shell here).
long euler(const t::Body& b) {
  long v = 0, e = 0, f = 0, l = 0;
  for (const auto& x : b.vertices) v += x.alive ? 1 : 0;
  for (const auto& x : b.edges) e += x.alive ? 1 : 0;
  for (const auto& x : b.faces) f += x.alive ? 1 : 0;
  for (const auto& x : b.loops) l += x.alive ? 1 : 0;
  return v - e + 2 * f - l;
}

// The live faces of a shell's face list, in list order (at most 1000).
Ring face_list(const t::Body& b, t::ShellId s) {
  Ring r;
  for (t::FaceId f = t::at(b, s).first_face; f.valid() && r.size() < 1000; f = t::at(b, f).next) r.push_back(f.index);
  return r;
}

// The loops of a face, in list order (at most 1000).
Ring loop_list(const t::Body& b, t::FaceId f) {
  Ring r;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid() && r.size() < 1000; l = t::at(b, l).next) r.push_back(l.index);
  return r;
}

}  // namespace

CAD_TEST(cube_round_trip) {
  t::Body b = topo_test::cube(kTol);
  t::at(b, t::FaceId{0}).reversed = true;  // the new face is not reversed whatever its old face is
  const Ring faces0 = face_list(b, t::ShellId{0});
  CAD_REQUIRE(faces0.size() == 6u);
  const t::KfmrhResult k = *t::kfmrh(b, t::FaceId{0}, t::FaceId{1});
  CAD_REQUIRE(euler(b) == 0);
  const t::Body b1 = b;
  const std::optional<t::MfkrhResult> m = t::mfkrh(b, k.loop);
  CAD_REQUIRE(m.has_value());
  CAD_CHECK(m->face == t::FaceId{6});
  // The expected body, by hand: a seventh face record; the loop back on its own; the face list.
  t::Body want = b1;
  t::Face g;
  g.surface = t::SurfaceRef{};
  g.reversed = false;
  g.shell = t::ShellId{0};
  g.first_loop = k.loop;
  g.next = t::FaceId{};
  g.alive = true;
  want.faces.push_back(g);
  t::at(want, k.loop).face = t::FaceId{6};
  t::at(want, k.loop).next = t::LoopId{};
  t::at(want, t::at(want, t::FaceId{0}).first_loop).next = t::LoopId{};
  t::FaceId last = t::at(want, t::ShellId{0}).first_face;
  while (t::at(want, last).next.valid()) last = t::at(want, last).next;
  t::at(want, last).next = t::FaceId{6};
  CAD_CHECK(dump(b) == dump(want));
  CAD_CHECK(valid(b) && euler(b) == 2);
  // The face list: the old one without face 1, then the new face.
  Ring expect;
  for (const std::uint32_t f : faces0)
    if (f != 1) expect.push_back(f);
  expect.push_back(6);
  CAD_CHECK(face_list(b, t::ShellId{0}) == expect);
  CAD_CHECK(loop_list(b, t::FaceId{0}).size() == 1u);
  CAD_CHECK(loop_list(b, t::FaceId{6}) == Ring{k.loop.index});
}

CAD_TEST(two_holes) {
  // kfmrh twice gives face 0 the loops [outer, l1, l2] (genus 2, V - E + 2F - L = -2).
  for (const bool middle_first : {true, false}) {
    t::Body b = topo_test::cube(kTol);
    const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
    const t::LoopId l1 = t::kfmrh(b, t::FaceId{0}, t::FaceId{1})->loop;
    const t::LoopId l2 = t::kfmrh(b, t::FaceId{0}, t::FaceId{2})->loop;
    CAD_REQUIRE((loop_list(b, t::FaceId{0}) == Ring{outer.index, l1.index, l2.index}));
    CAD_REQUIRE(valid(b) && euler(b) == -2);
    const t::LoopId first = middle_first ? l1 : l2, second = middle_first ? l2 : l1;
    const std::optional<t::MfkrhResult> m1 = t::mfkrh(b, first);
    CAD_REQUIRE(m1.has_value());
    CAD_CHECK((loop_list(b, t::FaceId{0}) == Ring{outer.index, second.index}));
    CAD_CHECK(loop_list(b, m1->face) == Ring{first.index});
    CAD_CHECK(t::at(b, first).face == m1->face);
    CAD_CHECK(valid(b) && euler(b) == 0);
    const std::optional<t::MfkrhResult> m2 = t::mfkrh(b, second);
    CAD_REQUIRE(m2.has_value());
    CAD_CHECK(m2->face == t::FaceId{m1->face.index + 1});
    CAD_CHECK(loop_list(b, t::FaceId{0}) == Ring{outer.index});
    CAD_CHECK(loop_list(b, m2->face) == Ring{second.index});
    CAD_CHECK(valid(b) && euler(b) == 2);
    const Ring fl = face_list(b, t::ShellId{0});
    CAD_CHECK(fl.size() == 6u);
    CAD_CHECK(fl.size() >= 2u && fl[fl.size() - 2] == m1->face.index && fl.back() == m2->face.index);
  }
}

CAD_TEST(alternate_many_times) {
  t::Body b = topo_test::cube(kTol);
  t::FaceId cap{1};
  for (int k = 0; k < 20; ++k) {
    const std::optional<t::KfmrhResult> h = t::kfmrh(b, t::FaceId{0}, cap);
    CAD_REQUIRE(h.has_value());
    CAD_CHECK(valid(b) && euler(b) == 0);
    const std::optional<t::MfkrhResult> m = t::mfkrh(b, h->loop);
    CAD_REQUIRE(m.has_value());
    CAD_CHECK(m->face == t::FaceId{static_cast<std::uint32_t>(6 + k)});
    CAD_CHECK(valid(b) && euler(b) == 2);
    CAD_CHECK(face_list(b, t::ShellId{0}).size() == 6u);
    cap = m->face;
  }
  CAD_CHECK(b.faces.size() == 26u);
}

CAD_TEST(failures_change_nothing) {
  t::Body b = topo_test::cube(kTol);
  const t::LoopId hole = t::kfmrh(b, t::FaceId{0}, t::FaceId{1})->loop;
  const std::string d = dump(b);
  CAD_CHECK(!t::mfkrh(b, t::LoopId{}).has_value());
  CAD_CHECK(!t::mfkrh(b, t::LoopId{static_cast<std::uint32_t>(b.loops.size())}).has_value());
  // Every face's outer loop, face 0's included.
  for (std::uint32_t f = 0; f < b.faces.size(); ++f)
    if (b.faces[f].alive) CAD_CHECK(!t::mfkrh(b, t::at(b, t::FaceId{f}).first_loop).has_value());
  CAD_CHECK(dump(b) == d);
  // A dead loop: kef kills the loop of the face it removes. Edge 4 runs between two side faces.
  t::Body c = topo_test::cube(kTol);
  const t::KefResult kr = *t::kef(c, t::EdgeId{4});
  const std::string d2 = dump(c);
  CAD_CHECK(!t::at(c, kr.loop).alive);
  CAD_CHECK(!t::mfkrh(c, kr.loop).has_value());
  CAD_CHECK(dump(c) == d2);
  // A dead hole loop (marked dead by hand: the body is no longer valid, but precondition 1 is
  // checked before anything else is read).
  t::Body e = b;
  t::at(e, hole).alive = false;
  const std::string d3 = dump(e);
  CAD_CHECK(!t::mfkrh(e, hole).has_value());
  CAD_CHECK(dump(e) == d3);
  CAD_CHECK(t::mfkrh(b, hole).has_value());
}
