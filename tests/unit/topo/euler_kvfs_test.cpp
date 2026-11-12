// euler_kvfs_test.cpp — acceptance tests for T-094: the inverse Euler operator kvfs in
// cad/topo/euler_inverse.hpp (kill a lump that holds only what mvfs made; the inverse of mvfs).
//
// - mvfs then kvfs on an empty body: every record dead, fields otherwise as mvfs wrote them, first_lump
//   invalid again;
// - three lumps: killing the middle, the first and the last, each compared with the expected body
//   field by field; the lump list after each;
// - a cube plus many mvfs and kvfs in random order: the lump list matches a model, valid after every
//   step, and kvfs on the cube's lump always fails;
// - a failed precondition returns nullopt and leaves the body exactly as it was: invalid, out of range,
//   dead, a lump with two shells, a shell with two faces, a face with two loops, a loop with edges.
//
// Precondition 5 tests both `first` invalid and `vertex` valid. On a body with no topological defect a
// loop has exactly one of the two, so either test alone refuses a loop with edges; dropping one of
// them cannot be told apart here.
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

// The body's lump list, in list order (at most 1000).
Ring lump_list(const t::Body& b) {
  Ring r;
  for (t::LumpId l = b.first_lump; l.valid() && r.size() < 1000; l = t::at(b, l).next) r.push_back(l.index);
  return r;
}

// want with the five records of lump l (as mvfs made them) marked dead.
void kill_five(t::Body& want, t::LumpId l) {
  const t::ShellId s = t::at(want, l).first_shell;
  const t::FaceId f = t::at(want, s).first_face;
  const t::LoopId o = t::at(want, f).first_loop;
  const t::VertexId v = t::at(want, o).vertex;
  t::at(want, l).alive = false;
  t::at(want, s).alive = false;
  t::at(want, f).alive = false;
  t::at(want, o).alive = false;
  t::at(want, v).alive = false;
}

std::uint64_t rng_state = 0x6B7F5u;
std::uint32_t rnd(std::uint32_t n) {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<std::uint32_t>((rng_state >> 33) % n);
}

}  // namespace

CAD_TEST(round_trip_on_empty_body) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult r = t::mvfs(b, cad::math::Point3{1.0, 2.0, 3.0});
  t::Body want = b;
  const std::optional<t::KvfsResult> k = t::kvfs(b, r.lump);
  CAD_REQUIRE(k.has_value());
  CAD_CHECK(k->shell == r.shell);
  CAD_CHECK(k->face == r.face);
  CAD_CHECK(k->loop == r.loop);
  CAD_CHECK(k->vertex == r.vertex);
  kill_five(want, r.lump);
  want.first_lump = t::LumpId{};
  CAD_CHECK(dump(b) == dump(want));
  CAD_CHECK(!b.first_lump.valid());
  CAD_CHECK(valid(b));
  // Killing it again fails: the lump is dead.
  CAD_CHECK(!t::kvfs(b, r.lump).has_value());
  CAD_CHECK(dump(b) == dump(want));
  // A new mvfs becomes the first lump again.
  const t::MvfsResult r2 = t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
  CAD_CHECK(r2.lump == t::LumpId{1});
  CAD_CHECK(lump_list(b) == Ring{1});
  CAD_CHECK(valid(b));
}

CAD_TEST(three_lumps_each_position) {
  // order: which of lumps 0, 1, 2 to kill first, second, third.
  const std::vector<Ring> orders{{1, 0, 2}, {0, 1, 2}, {2, 1, 0}, {0, 2, 1}, {2, 0, 1}, {1, 2, 0}};
  for (const Ring& order : orders) {
    t::Body b;
    b.tol = kTol;
    for (int i = 0; i < 3; ++i) t::mvfs(b, cad::math::Point3{static_cast<double>(i), 0.0, 0.0});
    Ring model{0, 1, 2};
    for (const std::uint32_t victim : order) {
      t::Body want = b;
      // Unlink by hand.
      const t::LumpId l{victim};
      if (want.first_lump == l) {
        want.first_lump = t::at(want, l).next;
      } else {
        t::LumpId x = want.first_lump;
        while (t::at(want, x).next != l) x = t::at(want, x).next;
        t::at(want, x).next = t::at(want, l).next;
      }
      kill_five(want, l);
      const std::optional<t::KvfsResult> k = t::kvfs(b, l);
      CAD_REQUIRE(k.has_value());
      CAD_CHECK(k->vertex == t::VertexId{victim});
      CAD_CHECK(dump(b) == dump(want));
      Ring next_model;
      for (const std::uint32_t m : model)
        if (m != victim) next_model.push_back(m);
      model = next_model;
      CAD_CHECK(lump_list(b) == model);
      CAD_CHECK(valid(b));
    }
    CAD_CHECK(!b.first_lump.valid());
  }
}

CAD_TEST(random_with_cube) {
  t::Body b = topo_test::cube(kTol);
  CAD_REQUIRE(lump_list(b) == Ring{0});
  Ring model{0};
  for (int step = 0; step < 300; ++step) {
    if (model.size() == 1 || rnd(3) == 0) {
      const t::MvfsResult r = t::mvfs(b, cad::math::Point3{static_cast<double>(step), 1.0, -1.0});
      model.push_back(r.lump.index);
    } else {
      const std::size_t pick = 1 + rnd(static_cast<std::uint32_t>(model.size() - 1));
      const std::uint32_t victim = model[pick];
      CAD_REQUIRE(t::kvfs(b, t::LumpId{victim}).has_value());
      model.erase(model.begin() + static_cast<std::ptrdiff_t>(pick));
    }
    if (step % 10 == 0) {
      // The cube's lump has six faces: never killed, and the body stays as it was.
      const std::string before = dump(b);
      CAD_CHECK(!t::kvfs(b, t::LumpId{0}).has_value());
      CAD_CHECK(dump(b) == before);
    }
    CAD_CHECK(lump_list(b) == model);
    CAD_CHECK(valid(b));
  }
}

CAD_TEST(failures_change_nothing) {
  auto fails_unchanged = [](t::Body& b, t::LumpId l) {
    const std::string before = dump(b);
    const bool failed = !t::kvfs(b, l).has_value();
    return failed && dump(b) == before;
  };
  {
    t::Body b;
    b.tol = kTol;
    t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
    CAD_CHECK(fails_unchanged(b, t::LumpId{}));
    CAD_CHECK(fails_unchanged(b, t::LumpId{1}));
    CAD_CHECK(fails_unchanged(b, t::LumpId{77}));
  }
  {
    // A loop with edges: mvfs then a spur.
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult r = t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
    CAD_REQUIRE(t::mev(b, r.loop, t::CoedgeId{}, cad::math::Point3{1.0, 0.0, 0.0}).has_value());
    CAD_CHECK(fails_unchanged(b, r.lump));
  }
  {
    // A face with two loops: mvfs, a spur, then kemr splits its ring into two isolated-vertex loops.
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult r = t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
    const t::MevResult m = *t::mev(b, r.loop, t::CoedgeId{}, cad::math::Point3{1.0, 0.0, 0.0});
    CAD_REQUIRE(t::kemr(b, m.c1).has_value());
    CAD_REQUIRE(t::at(b, r.loop).next.valid());
    CAD_REQUIRE(!t::at(b, r.loop).first.valid());
    CAD_CHECK(fails_unchanged(b, r.lump));
  }
  {
    // A shell with two faces: mvfs, two spurs, mef.
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult r = t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
    const t::MevResult m1 = *t::mev(b, r.loop, t::CoedgeId{}, cad::math::Point3{1.0, 0.0, 0.0});
    const t::MevResult m2 = *t::mev(b, r.loop, m1.c1, cad::math::Point3{1.0, 1.0, 0.0});
    CAD_REQUIRE(t::mef(b, r.loop, m2.c1, m1.c2).has_value());
    CAD_REQUIRE(t::at(b, r.face).next.valid());
    CAD_CHECK(fails_unchanged(b, r.lump));
    CAD_CHECK(valid(b));
  }
  {
    // A shell with two faces, each an isolated-vertex loop, made by hand: lump 1's face moved into
    // lump 0's shell (so only the one-face rule refuses it).
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult r0 = t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
    const t::MvfsResult r1 = t::mvfs(b, cad::math::Point3{5.0, 0.0, 0.0});
    t::at(b, r0.face).next = r1.face;
    t::at(b, r1.face).shell = r0.shell;
    t::at(b, r0.lump).next = t::LumpId{};
    t::at(b, r1.lump).alive = false;
    t::at(b, r1.shell).alive = false;
    CAD_CHECK(fails_unchanged(b, r0.lump));
    t::at(b, r0.face).next = t::FaceId{};
    CAD_CHECK(t::kvfs(b, r0.lump).has_value());
  }
  {
    // A lump with two shells, made by hand: lump 1's shell moved into lump 0 as a void.
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult r0 = t::mvfs(b, cad::math::Point3{0.0, 0.0, 0.0});
    const t::MvfsResult r1 = t::mvfs(b, cad::math::Point3{5.0, 0.0, 0.0});
    t::at(b, r0.shell).next = r1.shell;
    t::at(b, r1.shell).lump = r0.lump;
    t::at(b, r0.lump).next = t::LumpId{};
    t::at(b, r1.lump).alive = false;
    CAD_CHECK(fails_unchanged(b, r0.lump));
    CAD_CHECK(fails_unchanged(b, r1.lump));  // dead
    // With the void taken out again, the lump goes.
    t::at(b, r0.shell).next = t::ShellId{};
    CAD_CHECK(t::kvfs(b, r0.lump).has_value());
    CAD_CHECK(!b.first_lump.valid());
  }
}
