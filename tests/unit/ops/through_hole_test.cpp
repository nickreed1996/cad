// through_hole_test.cpp — acceptance tests for T-096: add_through_hole in cad/ops/through_hole.hpp.
//
// - exact_sequence: one hole in a square prism, compared field by field with a body built by calling
//   the Euler operators with the arguments the task fixes, plus the returned handles;
// - rings_and_indices: holes of 3 .. 8 vertices: every ring the contract lists, vertex points, counts;
// - loop_order: three holes: the loop lists of top and bottom;
// - random_plates: plates with up to 4 holes, rotated, with planes and lines added here: no topological
//   or geometric defect, the polyhedron volume and the mesh volume equal the expected one, the mesh is
//   closed, and every hole ring is clockwise about its face's outward normal;
// - failures_change_nothing: each precondition, body unchanged.
#include "cad/ops/through_hole.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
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

// Start vertices of a loop's ring, from its `first` (at most 1000).
Ring ring(const t::Body& b, t::LoopId l) {
  Ring r;
  const t::CoedgeId c0 = t::at(b, l).first;
  t::CoedgeId c = c0;
  do {
    r.push_back(t::start(b, c).index);
    c = t::at(b, c).next;
  } while (c != c0 && r.size() < 1000);
  return r;
}

Ring loop_list(const t::Body& b, t::FaceId f) {
  Ring r;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid() && r.size() < 1000; l = t::at(b, l).next) r.push_back(l.index);
  return r;
}

struct Counts {
  long v = 0, e = 0, f = 0, l = 0;
};
Counts live(const t::Body& b) {
  Counts c;
  for (const auto& x : b.vertices) c.v += x.alive ? 1 : 0;
  for (const auto& x : b.edges) c.e += x.alive ? 1 : 0;
  for (const auto& x : b.faces) c.f += x.alive ? 1 : 0;
  for (const auto& x : b.loops) c.l += x.alive ? 1 : 0;
  return c;
}

Vec3 newell(const t::Body& b, t::LoopId l) {
  Vec3 n{0.0, 0.0, 0.0};
  const t::CoedgeId c0 = t::at(b, l).first;
  t::CoedgeId c = c0;
  do {
    const Point3 p = t::at(b, t::start(b, c)).point;
    const Point3 q = t::at(b, t::end(b, c)).point;
    n.x += (p.y - q.y) * (p.z + q.z);
    n.y += (p.z - q.z) * (p.x + q.x);
    n.z += (p.x - q.x) * (p.y + q.y);
    c = t::at(b, c).next;
  } while (c != c0);
  return n;
}

// Planes from each live face's outer ring (Newell normal: outward when the ring is anticlockwise about
// the outward normal), lines along every edge.
void add_geometry(t::Body& b) {
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    if (!b.faces[f].alive) continue;
    const t::LoopId l = b.faces[f].first_loop;
    const t::CoedgeId c = t::at(b, l).first;
    const Point3 o = t::at(b, t::start(b, c)).point;
    const Point3 o2 = t::at(b, t::end(b, c)).point;
    b.faces[f].surface = t::add_surface(b, *cad::geom::make_plane(o, newell(b, l), o2 - o, 0.0));
  }
  for (t::Edge& e : b.edges) {
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    e.curve = t::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }
}

// Bit-for-bit equal points (the operators copy points; no arithmetic touches them).
bool same(Point3 a, Point3 c) {
  return std::bit_cast<std::uint64_t>(a.x) == std::bit_cast<std::uint64_t>(c.x) &&
         std::bit_cast<std::uint64_t>(a.y) == std::bit_cast<std::uint64_t>(c.y) &&
         std::bit_cast<std::uint64_t>(a.z) == std::bit_cast<std::uint64_t>(c.z);
}

// A regular m-gon, anticlockwise about +z, at height z.
std::vector<Point3> ngon(std::size_t m, double cx, double cy, double rad, double phase, double z) {
  std::vector<Point3> r;
  for (std::size_t k = 0; k < m; ++k) {
    const double a = phase + 2.0 * 3.141592653589793 * static_cast<double>(k) / static_cast<double>(m);
    r.push_back(Point3{cx + rad * std::cos(a), cy + rad * std::sin(a), z});
  }
  return r;
}

double area_xy(const std::vector<Point3>& p) {
  double s = 0.0;
  for (std::size_t k = 0; k < p.size(); ++k) {
    const Point3& a = p[k];
    const Point3& c = p[(k + 1) % p.size()];
    s += a.x * c.y - c.x * a.y;
  }
  return 0.5 * s;
}

std::uint64_t rng_state = 0x7407A11ULL;
double urand() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_state >> 11) * (1.0 / 9007199254740992.0);
}

const std::vector<Point3> kSquare{{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}, {0.0, 10.0, 0.0}};
const Vec3 kUp{0.0, 0.0, 2.0};
const Vec3 kDown{0.0, 0.0, -2.0};

}  // namespace

CAD_TEST(exact_sequence) {
  const std::vector<Point3> hole{{3.0, 3.0, 2.0}, {5.0, 3.0, 2.0}, {5.0, 5.0, 2.0}, {3.0, 5.0, 2.0}};
  t::Body b = *ops::prism_topology(kSquare, kUp, kTol);
  t::Body want = b;
  const std::optional<ops::ThroughHole> r = ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, hole, kDown);
  CAD_REQUIRE(r.has_value());
  // The sequence the task fixes, called here directly.
  const std::size_t m = hole.size();
  const t::LoopId l = t::at(want, t::FaceId{0}).first_loop;
  const t::CoedgeId x = t::at(want, l).first;
  const t::MevResult br = *t::mev(want, l, x, hole[0]);
  std::vector<t::CoedgeId> d(m);
  t::CoedgeId prev = br.c1;
  for (std::size_t k = 1; k < m; ++k) {
    prev = t::mev(want, l, prev, hole[k])->c1;
    d[k] = prev;
  }
  const t::MefResult cap = *t::mef(want, l, br.c1, prev);
  d[0] = cap.n2;
  const t::LoopId top_loop = t::kemr(want, br.c2)->loop;
  std::vector<t::CoedgeId> w(m);
  for (std::size_t k = 0; k < m; ++k) w[k] = t::mev(want, cap.loop, d[k], hole[k] + kDown)->c1;
  t::FaceId first_side{};
  t::CoedgeId a = w[0];
  for (std::size_t k = 0; k < m; ++k) {
    const t::MefResult s = *t::mef(want, cap.loop, a, w[(k + 1) % m]);
    if (k == 0) first_side = s.face;
    a = s.n1;
  }
  CAD_REQUIRE(t::kfmrh(want, t::FaceId{1}, cap.face).has_value());
  CAD_CHECK(dump(b) == dump(want));
  CAD_CHECK(r->top_loop == top_loop);
  CAD_CHECK(r->bottom_loop == cap.loop);
  CAD_CHECK(r->first_side == first_side);
  CAD_CHECK(r->first_top == br.vertex);
  // The indices for this case, by hand: prism V 8, F 6, L 6; cap face 6 and loop 6; kemr's loop 7;
  // sides 7 .. 10; Q 8 .. 11, H 12 .. 15.
  CAD_CHECK(r->top_loop == t::LoopId{7});
  CAD_CHECK(r->bottom_loop == t::LoopId{6});
  CAD_CHECK(r->first_side == t::FaceId{7});
  CAD_CHECK(r->first_top == t::VertexId{8});
  CAD_CHECK(!t::at(b, t::FaceId{6}).alive);
  CAD_CHECK(valid(b));
}

CAD_TEST(rings_and_indices) {
  for (std::size_t m = 3; m <= 8; ++m) {
    t::Body b = *ops::prism_topology(kSquare, kUp, kTol);
    const Counts c0 = live(b);
    const std::vector<Point3> hole = ngon(m, 5.0, 5.0, 2.0, 0.25, 2.0);
    const ops::ThroughHole r = *ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, hole, kDown);
    const Counts c1 = live(b);
    const long lm = static_cast<long>(m);
    CAD_CHECK(c1.v - c0.v == 2 * lm);
    CAD_CHECK(c1.e - c0.e == 3 * lm);
    CAD_CHECK(c1.f - c0.f == lm);
    CAD_CHECK(c1.l - c0.l == lm + 2);
    CAD_CHECK(c1.v - c1.e + 2 * c1.f - c1.l == 0);
    const std::uint32_t q = r.first_top.index;
    const std::uint32_t h = q + static_cast<std::uint32_t>(m);
    const auto Q = [&](std::size_t k) { return q + static_cast<std::uint32_t>(k % m); };
    const auto H = [&](std::size_t k) { return h + static_cast<std::uint32_t>(k % m); };
    for (std::size_t k = 0; k < m; ++k) {
      CAD_CHECK(same(t::at(b, t::VertexId{Q(k)}).point, hole[k]));
      CAD_CHECK(same(t::at(b, t::VertexId{H(k)}).point, hole[k] + kDown));
    }
    Ring top{Q(0)};
    for (std::size_t k = m - 1; k >= 1; --k) top.push_back(Q(k));
    CAD_CHECK(ring(b, r.top_loop) == top);
    Ring bot{H(m - 1)};
    for (std::size_t k = 0; k + 1 < m; ++k) bot.push_back(H(k));
    CAD_CHECK(ring(b, r.bottom_loop) == bot);
    for (std::size_t k = 0; k < m; ++k) {
      const t::FaceId s{r.first_side.index + static_cast<std::uint32_t>(k)};
      CAD_CHECK(t::at(b, s).alive);
      CAD_CHECK(loop_list(b, s).size() == 1u);
      CAD_CHECK(ring(b, t::at(b, s).first_loop) == (Ring{H(k + 1), H(k), Q(k), Q(k + 1)}));
    }
    CAD_CHECK(loop_list(b, t::FaceId{0}) == (Ring{0u, r.top_loop.index}));
    CAD_CHECK(loop_list(b, t::FaceId{1}) == (Ring{1u, r.bottom_loop.index}));
    CAD_CHECK(t::at(b, r.top_loop).face == t::FaceId{0});
    CAD_CHECK(t::at(b, r.bottom_loop).face == t::FaceId{1});
    CAD_CHECK(valid(b));
  }
}

CAD_TEST(loop_order) {
  t::Body b = *ops::prism_topology(kSquare, kUp, kTol);
  std::vector<ops::ThroughHole> r;
  r.push_back(*ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, ngon(4, 2.5, 2.5, 1.0, 0.1, 2.0), kDown));
  r.push_back(*ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, ngon(5, 7.5, 2.5, 1.0, 0.2, 2.0), kDown));
  r.push_back(*ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, ngon(3, 5.0, 7.5, 1.0, 0.3, 2.0), kDown));
  CAD_CHECK(loop_list(b, t::FaceId{0}) == (Ring{0u, r[2].top_loop.index, r[1].top_loop.index, r[0].top_loop.index}));
  CAD_CHECK(loop_list(b, t::FaceId{1}) ==
            (Ring{1u, r[0].bottom_loop.index, r[1].bottom_loop.index, r[2].bottom_loop.index}));
  const Counts c = live(b);
  CAD_CHECK(c.v - c.e + 2 * c.f - c.l == -4);
  CAD_CHECK(valid(b));
}

CAD_TEST(random_plates) {
  for (int trial = 0; trial < 60; ++trial) {
    const double w = 8.0 + 8.0 * urand();
    const double d = 8.0 + 8.0 * urand();
    const double th = 0.5 + 3.0 * urand();
    std::vector<Point3> base{{0.0, 0.0, 0.0}, {w, 0.0, 0.0}, {w, d, 0.0}, {0.0, d, 0.0}};
    // Up to 4 holes, one per quadrant cell, each well inside its cell.
    const int nh = static_cast<int>(urand() * 5.0);
    std::vector<std::vector<Point3>> holes;
    for (int i = 0; i < nh; ++i) {
      const double cx = (i % 2 == 0 ? 0.25 : 0.75) * w;
      const double cy = (i / 2 == 0 ? 0.25 : 0.75) * d;
      const double rad = (0.05 + 0.15 * urand()) * (w < d ? w : d);
      const std::size_t m = 3 + static_cast<std::size_t>(urand() * 6.0);
      holes.push_back(ngon(m, cx, cy, rad, 6.0 * urand(), 0.0));
    }
    double want = area_xy(base) * th;
    for (const auto& hl : holes) want -= area_xy(hl) * th;
    // A rigid rotation about a random axis, applied to every point.
    const double ang = 6.0 * urand();
    const double tilt = 1.5 * urand();
    auto rot = [&](Point3 p) {
      const double x1 = p.x * std::cos(ang) - p.y * std::sin(ang);
      const double y1 = p.x * std::sin(ang) + p.y * std::cos(ang);
      const double y2 = y1 * std::cos(tilt) - p.z * std::sin(tilt);
      const double z2 = y1 * std::sin(tilt) + p.z * std::cos(tilt);
      return Point3{x1 + 3.0, y2 - 1.0, z2 + 0.5};
    };
    const Point3 o = rot(Point3{0.0, 0.0, 0.0});
    const Point3 top = rot(Point3{0.0, 0.0, th});
    const Vec3 hv = top - o;
    std::vector<Point3> rb;
    for (const Point3& p : base) rb.push_back(rot(p));
    t::Body b = *ops::prism_topology(rb, hv, kTol);
    std::vector<ops::ThroughHole> made;
    for (const auto& hl : holes) {
      std::vector<Point3> rh;
      for (const Point3& p : hl) rh.push_back(rot(p) + hv);
      const std::optional<ops::ThroughHole> r = ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, rh, -hv);
      CAD_REQUIRE(r.has_value());
      made.push_back(*r);
    }
    CAD_CHECK(valid(b));
    const Counts c = live(b);
    CAD_CHECK(c.v - c.e + 2 * c.f - c.l == 2 - 2 * static_cast<long>(holes.size()));
    add_geometry(b);
    CAD_CHECK(t::check_geometry(b).empty());
    // Hole rings clockwise about each face's outward normal.
    const Vec3 n0 = newell(b, t::at(b, t::FaceId{0}).first_loop);
    const Vec3 n1 = newell(b, t::at(b, t::FaceId{1}).first_loop);
    CAD_CHECK(cad::math::dot(n0, hv) > 0.0);
    CAD_CHECK(cad::math::dot(n1, hv) < 0.0);
    for (const ops::ThroughHole& r : made) {
      CAD_CHECK(cad::math::dot(newell(b, r.top_loop), n0) < 0.0);
      CAD_CHECK(cad::math::dot(newell(b, r.bottom_loop), n1) < 0.0);
    }
    const std::optional<double> vol = t::polyhedron_volume(b);
    CAD_REQUIRE(vol.has_value());
    CAD_CHECK(std::fabs(*vol - want) <= 1e-9 * want);
    const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(b);
    CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
    CAD_CHECK(cad::mesh::is_closed_oriented(mb.mesh));
    CAD_CHECK(std::fabs(cad::mesh::mesh_volume(mb.mesh) - want) <= 1e-9 * want);
  }
}

CAD_TEST(failures_change_nothing) {
  const std::vector<Point3> hole{{3.0, 3.0, 2.0}, {5.0, 3.0, 2.0}, {5.0, 5.0, 2.0}, {3.0, 5.0, 2.0}};
  t::Body b = *ops::prism_topology(kSquare, kUp, kTol);
  auto fails_unchanged = [&b](t::FaceId top, t::FaceId bottom, const std::vector<Point3>& h) {
    const std::string before = dump(b);
    const bool failed = !ops::add_through_hole(b, top, bottom, h, kDown).has_value();
    return failed && dump(b) == before;
  };
  // 1. fewer than 3 points.
  CAD_CHECK(fails_unchanged(t::FaceId{0}, t::FaceId{1}, {}));
  CAD_CHECK(fails_unchanged(t::FaceId{0}, t::FaceId{1}, {hole[0], hole[1]}));
  // 2. out of range, invalid, the same face, a dead face.
  CAD_CHECK(fails_unchanged(t::FaceId{}, t::FaceId{1}, hole));
  CAD_CHECK(fails_unchanged(t::FaceId{0}, t::FaceId{}, hole));
  CAD_CHECK(fails_unchanged(t::FaceId{99}, t::FaceId{1}, hole));
  CAD_CHECK(fails_unchanged(t::FaceId{0}, t::FaceId{99}, hole));
  CAD_CHECK(fails_unchanged(t::FaceId{0}, t::FaceId{0}, hole));
  {
    t::Body c = b;
    const ops::ThroughHole r = *ops::add_through_hole(c, t::FaceId{0}, t::FaceId{1}, hole, kDown);
    const t::FaceId dead{r.first_side.index - 1};  // the cap, killed by kfmrh
    CAD_REQUIRE(!t::at(c, dead).alive);
    const std::string before = dump(c);
    CAD_CHECK(!ops::add_through_hole(c, dead, t::FaceId{1}, hole, kDown).has_value());
    CAD_CHECK(!ops::add_through_hole(c, t::FaceId{0}, dead, hole, kDown).has_value());
    CAD_CHECK(dump(c) == before);
  }
  // 3. different shells: a second lump from mvfs.
  const t::MvfsResult extra = t::mvfs(b, Point3{50.0, 0.0, 0.0});
  CAD_CHECK(fails_unchanged(t::FaceId{0}, extra.face, hole));
  CAD_CHECK(fails_unchanged(extra.face, t::FaceId{1}, hole));
  // 4. top's outer loop holds only a vertex: the mvfs face, with a second face in its shell.
  const t::MevResult m1 = *t::mev(b, extra.loop, t::CoedgeId{}, Point3{51.0, 0.0, 0.0});
  CAD_REQUIRE(t::kemr(b, m1.c1).has_value());  // two isolated-vertex loops in extra.face
  CAD_REQUIRE(!t::at(b, t::at(b, extra.face).first_loop).first.valid());
  {
    // A shell holding an isolated-vertex face and another face: give extra's shell a second face by
    // hand-free means — mef on the second (isolated) loop makes a face in the same shell.
    const t::LoopId second = t::at(b, t::at(b, extra.face).first_loop).next;
    const t::MefResult g = *t::mef(b, second, t::CoedgeId{}, t::CoedgeId{});
    CAD_CHECK(fails_unchanged(extra.face, g.face, hole));
  }
}
