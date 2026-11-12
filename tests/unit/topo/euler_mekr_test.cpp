// euler_mekr_test.cpp — acceptance tests for T-090: the inverse Euler operator mekr in
// cad/topo/euler_inverse.hpp (make an edge between two loops of one face, killing the second loop:
// the inverse of kemr).
//
// - the cube with a hole (kfmrh): mekr from the outer loop to the hole, the whole body exactly as the
//   rule says, valid, V - E + 2F - L unchanged;
// - a spur taken apart by kemr (isolated-vertex loop at the tip) and put back by mekr: the same ring
//   of vertices as before kemr;
// - keep an isolated-vertex loop and kill a hole; both isolated-vertex loops;
// - mekr and kemr alternated many times: valid after every step, the rings back each time;
// - a failed precondition returns nullopt and leaves the body exactly as it was.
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
using cad::math::Point3;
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

// The loops of a face, in list order (at most 1000).
Ring loop_list(const t::Body& b, t::FaceId f) {
  Ring r;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid() && r.size() < 1000; l = t::at(b, l).next) r.push_back(l.index);
  return r;
}

// The start vertices of a loop's ring, walking next from coedge c (at most 1000).
Ring vertex_ring(const t::Body& b, t::CoedgeId c) {
  Ring r;
  t::CoedgeId x = c;
  do {
    r.push_back(t::start(b, x).index);
    x = t::at(b, x).next;
  } while (x != c && r.size() < 1000);
  return r;
}

// The coedges of a loop's ring from its first, following next (at most 1000).
std::vector<t::CoedgeId> coedges(const t::Body& b, t::LoopId l) {
  std::vector<t::CoedgeId> r;
  const t::CoedgeId c0 = t::at(b, l).first;
  if (!c0.valid()) return r;
  t::CoedgeId x = c0;
  do {
    r.push_back(x);
    x = t::at(b, x).next;
  } while (x != c0 && r.size() < 1000);
  return r;
}

// Each coedge's loop field is l, and next/prev agree, all the way round.
bool ring_owned(const t::Body& b, t::LoopId l) {
  for (const t::CoedgeId c : coedges(b, l))
    if (t::at(b, c).loop != l || t::at(b, t::at(b, c).next).prev != c) return false;
  return true;
}

// A spur from end(after) into face 0's outer loop, then kemr on its returning coedge: the outer loop
// keeps its ring, and a new isolated-vertex loop holds the tip. Returns that loop.
t::LoopId isolated_tip(t::Body& b, t::LoopId outer, t::CoedgeId after, Point3 p) {
  const t::MevResult m = *t::mev(b, outer, after, p);
  return t::kemr(b, m.c2)->loop;
}

}  // namespace

CAD_TEST(hole_bridge_exact) {
  t::Body b = topo_test::cube(kTol);
  const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
  const t::LoopId hole = t::kfmrh(b, t::FaceId{0}, t::FaceId{1})->loop;
  CAD_REQUIRE((loop_list(b, t::FaceId{0}) == Ring{outer.index, hole.index}));
  CAD_REQUIRE(valid(b) && euler(b) == 0);
  // Not the loops' first coedges, so that keep.first visibly moves to n1.
  const t::CoedgeId a = t::at(b, t::at(b, outer).first).next;
  const t::CoedgeId z = t::at(b, t::at(b, t::at(b, hole).first).next).next;
  const t::CoedgeId an = t::at(b, a).next, zn = t::at(b, z).next;
  const std::vector<t::CoedgeId> hole_ring = coedges(b, hole);
  const t::Body b1 = b;
  const std::optional<t::MekrResult> r = t::mekr(b, outer, a, hole, z);
  CAD_REQUIRE(r.has_value());
  const t::EdgeId e{static_cast<std::uint32_t>(b1.edges.size())};
  const t::CoedgeId n1{static_cast<std::uint32_t>(b1.coedges.size())};
  const t::CoedgeId n2{static_cast<std::uint32_t>(b1.coedges.size() + 1)};
  CAD_CHECK(r->edge == e && r->n1 == n1 && r->n2 == n2);
  // The expected body, by hand.
  t::Body want = b1;
  want.edges.push_back(t::Edge{t::CurveRef{}, 0.0, 0.0, t::end(b1, a), t::end(b1, z), n1, b1.tol, true});
  want.coedges.push_back(t::Coedge{e, outer, zn, a, n2, false, true});
  want.coedges.push_back(t::Coedge{e, outer, an, z, n1, true, true});
  t::at(want, a).next = n1;
  t::at(want, an).prev = n2;
  t::at(want, z).next = n2;
  t::at(want, zn).prev = n1;
  for (const t::CoedgeId c : hole_ring) t::at(want, c).loop = outer;
  t::at(want, outer).first = n1;
  t::at(want, outer).next = t::at(b1, hole).next;
  t::at(want, hole).alive = false;
  CAD_CHECK(dump(b) == dump(want));
  CAD_CHECK(valid(b) && euler(b) == 0);
  CAD_CHECK(loop_list(b, t::FaceId{0}) == Ring{outer.index});
  CAD_CHECK(coedges(b, outer).size() == 10u);
  CAD_CHECK(ring_owned(b, outer));
}

CAD_TEST(spur_round_trip) {
  t::Body b = topo_test::cube(kTol);
  const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
  const t::CoedgeId after = t::at(b, outer).first;
  const t::MevResult m = *t::mev(b, outer, after, Point3{0.5, 0.5, 0.0});
  const Ring before = vertex_ring(b, after);
  CAD_REQUIRE(before.size() == 6u);
  const t::LoopId tip = t::kemr(b, m.c2)->loop;
  CAD_REQUIRE(!t::at(b, tip).first.valid() && t::at(b, tip).vertex == m.vertex);
  CAD_REQUIRE((loop_list(b, t::FaceId{0}) == Ring{outer.index, tip.index}));
  CAD_REQUIRE(valid(b));
  const long chi = euler(b);
  const std::optional<t::MekrResult> r = t::mekr(b, outer, after, tip, t::CoedgeId{});
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(vertex_ring(b, after) == before);
  CAD_CHECK(t::at(b, after).next == r->n1 && t::at(b, r->n1).next == r->n2);
  CAD_CHECK(t::at(b, r->edge).v0 == t::end(b, after) && t::at(b, r->edge).v1 == m.vertex);
  CAD_CHECK(!t::at(b, tip).alive && t::at(b, tip).vertex == m.vertex);  // dead, fields kept
  CAD_CHECK(loop_list(b, t::FaceId{0}) == Ring{outer.index});
  CAD_CHECK(t::at(b, outer).first == r->n1 && !t::at(b, outer).vertex.valid());
  CAD_CHECK(ring_owned(b, outer));
  CAD_CHECK(valid(b) && euler(b) == chi);
}

CAD_TEST(isolated_keep_and_hole) {
  // Face 0 with loops [outer, tip, hole]: keep the isolated tip loop, kill the hole.
  t::Body b = topo_test::cube(kTol);
  const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
  const t::LoopId hole = t::kfmrh(b, t::FaceId{0}, t::FaceId{1})->loop;
  const t::LoopId tip = isolated_tip(b, outer, t::at(b, outer).first, Point3{0.5, 0.5, 0.0});
  CAD_REQUIRE((loop_list(b, t::FaceId{0}) == Ring{outer.index, tip.index, hole.index}));
  CAD_REQUIRE(valid(b));
  const long chi = euler(b);
  const t::VertexId tv = t::at(b, tip).vertex;
  const t::CoedgeId z = t::at(b, hole).first;
  const t::CoedgeId zn = t::at(b, z).next;
  const std::optional<t::MekrResult> r = t::mekr(b, tip, t::CoedgeId{}, hole, z);
  CAD_REQUIRE(r.has_value());
  // tip's ring: n1 (tip vertex out to end(z)), the hole's ring from zn round to z, n2 back.
  CAD_CHECK(t::at(b, tip).first == r->n1 && !t::at(b, tip).vertex.valid());
  CAD_CHECK(t::at(b, r->n1).prev == r->n2 && t::at(b, r->n1).next == zn && t::at(b, r->n2).prev == z &&
            t::at(b, r->n2).next == r->n1);
  CAD_CHECK(t::at(b, r->edge).v0 == tv && t::at(b, r->edge).v1 == t::end(b, z));
  CAD_CHECK(coedges(b, tip).size() == 6u);
  CAD_CHECK(ring_owned(b, tip));
  CAD_CHECK((loop_list(b, t::FaceId{0}) == Ring{outer.index, tip.index}));
  CAD_CHECK(!t::at(b, hole).alive && t::at(b, hole).first == z);
  CAD_CHECK(valid(b) && euler(b) == chi);
}

CAD_TEST(both_isolated) {
  // Two spurs taken apart: face 0's loops [outer, t2, t1] (kemr puts each new loop right after
  // outer). Join t2 and t1 by an edge: a loop of two coedges, n1 and n2.
  t::Body b = topo_test::cube(kTol);
  const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
  const t::LoopId t1 = isolated_tip(b, outer, t::at(b, outer).first, Point3{0.3, 0.5, 0.0});
  const t::LoopId t2 = isolated_tip(b, outer, t::at(b, outer).first, Point3{0.7, 0.5, 0.0});
  CAD_REQUIRE((loop_list(b, t::FaceId{0}) == Ring{outer.index, t2.index, t1.index}));
  CAD_REQUIRE(valid(b));
  const long chi = euler(b);
  const t::VertexId v1 = t::at(b, t1).vertex, v2 = t::at(b, t2).vertex;
  const std::optional<t::MekrResult> r = t::mekr(b, t2, t::CoedgeId{}, t1, t::CoedgeId{});
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(t::at(b, r->n1).next == r->n2 && t::at(b, r->n1).prev == r->n2);
  CAD_CHECK(t::at(b, r->n2).next == r->n1 && t::at(b, r->n2).prev == r->n1);
  CAD_CHECK(t::at(b, r->edge).v0 == v2 && t::at(b, r->edge).v1 == v1);
  CAD_CHECK(t::at(b, t2).first == r->n1 && !t::at(b, t2).vertex.valid());
  CAD_CHECK(ring_owned(b, t2));
  CAD_CHECK((loop_list(b, t::FaceId{0}) == Ring{outer.index, t2.index}));
  CAD_CHECK(!t::at(b, t1).alive);
  CAD_CHECK(valid(b) && euler(b) == chi);
}

CAD_TEST(alternate_with_kemr) {
  t::Body b = topo_test::cube(kTol);
  const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
  t::LoopId hole = t::kfmrh(b, t::FaceId{0}, t::FaceId{1})->loop;
  for (int k = 0; k < 20; ++k) {
    std::vector<t::CoedgeId> oc = coedges(b, outer), hc = coedges(b, hole);
    CAD_REQUIRE(oc.size() == 4u && hc.size() == 4u);
    const t::CoedgeId a = oc[static_cast<std::size_t>(k) % 4], z = hc[static_cast<std::size_t>(3 * k) % 4];
    const Ring ro = vertex_ring(b, t::at(b, a).next), rh = vertex_ring(b, t::at(b, z).next);
    const std::optional<t::MekrResult> r = t::mekr(b, outer, a, hole, z);
    CAD_REQUIRE(r.has_value());
    CAD_CHECK(valid(b) && euler(b) == 0);
    CAD_CHECK(loop_list(b, t::FaceId{0}).size() == 1u && coedges(b, outer).size() == 10u);
    // kemr on n2 gives back the two rings: the outer one from a's old next, the hole's from z's.
    const std::optional<t::KemrResult> k2 = t::kemr(b, r->n2);
    CAD_REQUIRE(k2.has_value());
    hole = k2->loop;
    CAD_CHECK(valid(b) && euler(b) == 0);
    CAD_CHECK(vertex_ring(b, t::at(b, outer).first) == ro);
    CAD_CHECK(vertex_ring(b, t::at(b, hole).first) == rh);
    CAD_CHECK(ring_owned(b, outer) && ring_owned(b, hole));
    CAD_CHECK((loop_list(b, t::FaceId{0}) == Ring{outer.index, hole.index}));
  }
}

CAD_TEST(failures_change_nothing) {
  t::Body b = topo_test::cube(kTol);
  const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
  const t::LoopId hole = t::kfmrh(b, t::FaceId{0}, t::FaceId{1})->loop;
  const t::LoopId tip = isolated_tip(b, outer, t::at(b, outer).first, Point3{0.5, 0.5, 0.0});
  const t::CoedgeId a = t::at(b, outer).first, z = t::at(b, hole).first;
  const t::LoopId other = t::at(b, t::FaceId{2}).first_loop;
  const t::CoedgeId oc = t::at(b, other).first;
  const auto none = t::CoedgeId{};
  const auto big_l = t::LoopId{static_cast<std::uint32_t>(b.loops.size())};
  const auto big_c = t::CoedgeId{static_cast<std::uint32_t>(b.coedges.size())};
  const std::string d = dump(b);
  CAD_CHECK(!t::mekr(b, t::LoopId{}, a, hole, z).has_value());
  CAD_CHECK(!t::mekr(b, big_l, a, hole, z).has_value());
  CAD_CHECK(!t::mekr(b, outer, a, t::LoopId{}, z).has_value());
  CAD_CHECK(!t::mekr(b, outer, a, big_l, z).has_value());
  CAD_CHECK(!t::mekr(b, hole, z, hole, z).has_value());          // keep == kill
  CAD_CHECK(!t::mekr(b, outer, a, other, oc).has_value());       // another face
  CAD_CHECK(!t::mekr(b, other, oc, hole, z).has_value());        // another face
  CAD_CHECK(!t::mekr(b, hole, z, outer, a).has_value());         // kill is the face's outer loop
  CAD_CHECK(!t::mekr(b, tip, none, outer, a).has_value());       // kill is the face's outer loop
  CAD_CHECK(!t::mekr(b, outer, z, hole, z).has_value());         // a not in keep
  CAD_CHECK(!t::mekr(b, outer, a, hole, a).has_value());         // z not in kill
  CAD_CHECK(!t::mekr(b, outer, big_c, hole, z).has_value());
  CAD_CHECK(!t::mekr(b, outer, a, hole, big_c).has_value());
  CAD_CHECK(!t::mekr(b, outer, none, hole, z).has_value());      // keep has coedges, a missing
  CAD_CHECK(!t::mekr(b, outer, a, hole, none).has_value());      // kill has coedges, z missing
  CAD_CHECK(!t::mekr(b, tip, a, hole, z).has_value());           // keep isolated, a given
  CAD_CHECK(!t::mekr(b, hole, z, tip, a).has_value());           // kill isolated, z given
  CAD_CHECK(dump(b) == d);
  // Dead records: kef kills an edge's coedges and a loop. Edge 4 runs between two side faces.
  t::Body c = topo_test::cube(kTol);
  const t::LoopId c_outer = t::at(c, t::FaceId{0}).first_loop;
  const t::LoopId c_hole = t::kfmrh(c, t::FaceId{0}, t::FaceId{1})->loop;
  const t::CoedgeId dead_c = t::at(c, t::EdgeId{4}).coedge;
  const t::KefResult kr = *t::kef(c, t::EdgeId{4});
  CAD_REQUIRE(!t::at(c, dead_c).alive && !t::at(c, kr.loop).alive);
  const std::string d2 = dump(c);
  const t::CoedgeId ca = t::at(c, c_outer).first, cz = t::at(c, c_hole).first;
  CAD_CHECK(!t::mekr(c, kr.loop, ca, c_hole, cz).has_value());
  CAD_CHECK(!t::mekr(c, c_outer, ca, kr.loop, cz).has_value());
  CAD_CHECK(!t::mekr(c, c_outer, dead_c, c_hole, cz).has_value());
  CAD_CHECK(!t::mekr(c, c_outer, ca, c_hole, dead_c).has_value());
  CAD_CHECK(dump(c) == d2);
  // Dead coedges still naming keep or kill as their loop: a spur added to each loop and removed by
  // kev, which kills the spur's coedges and changes no other field of theirs.
  const t::CoedgeId sa = t::mev(c, c_outer, ca, Point3{0.5, 0.2, 0.0})->c1;
  t::kev(c, t::at(c, sa).edge);
  const t::CoedgeId sz = t::mev(c, c_hole, cz, Point3{0.5, 0.8, 1.0})->c1;
  t::kev(c, t::at(c, sz).edge);
  CAD_REQUIRE(!t::at(c, sa).alive && t::at(c, sa).loop == c_outer && !t::at(c, sz).alive && t::at(c, sz).loop == c_hole);
  CAD_REQUIRE(valid(c));
  const std::string d3 = dump(c);
  CAD_CHECK(!t::mekr(c, c_outer, sa, c_hole, cz).has_value());
  CAD_CHECK(!t::mekr(c, c_outer, ca, c_hole, sz).has_value());
  CAD_CHECK(dump(c) == d3);
}
