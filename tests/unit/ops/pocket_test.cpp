// pocket_test.cpp — acceptance tests for T-125: pocket in cad/ops/pocket.hpp.
//
// - the SPEC §0 bracket: face mill 1, then the cable_slot pocket rect(center (50, 30), size (40, 12)),
//   depth 8: floor at Z = 11, four walls facing into the pocket, volume 114000 - 3840;
// - all six access directions on the block: the profile plane of D-012 (exact floor corners), floor and
//   wall planes, volumes;
// - pockets over the body's edge (notches), a pocket in a pocket, a pocket crossing another (floor in two
//   pieces), a slot across the whole body; a wall or floor in the plane of a face refused by the boolean;
//   a pocket that misses the body (no_cut); a floor in a void with walls that cut (not no_cut);
// - the helpers (detail::profile_axes, detail::profile_keeps_order); errors in order, fields empty.
#include "cad/ops/pocket.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "cad/ops/face_mill.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace o = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using o::PocketError;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNaN = std::numeric_limits<double>::quiet_NaN();

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool same_point(Point3 a, Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

cad::topo::Body block() {
  return o::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0},
                        Point3{0.0, 60.0, 0.0}},
                       Vec3{0.0, 0.0, 20.0}, kTol)
      .body;
}

// The bracket's stock after `top_face` (face mill 1 from +Z): 100 x 60 x 19.
cad::topo::Body milled() { return o::face_mill(block(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol).body; }

bool valid(const cad::topo::Body& b) { return cad::topo::check_topology(b).empty() && cad::topo::check_geometry(b).empty(); }

bool volume_is(const cad::topo::Body& b, double v) {
  const std::optional<double> got = cad::topo::polyhedron_volume(b);
  return got.has_value() && std::fabs(*got - v) < 1e-9 * v;
}

// Whether face f has outward normal n (within 1e-15 per component) and its plane passes within 1e-9 of p.
bool face_plane(const cad::topo::Body& b, std::uint32_t f, Vec3 n, Point3 p) {
  const cad::topo::Face& face = b.faces[f];
  const cad::geom::Plane& pl = b.planes[face.surface.index];
  const Vec3 nn = face.reversed ? -pl.normal : pl.normal;
  const double d = cad::math::dot(p - pl.origin, nn);
  return std::fabs(nn.x - n.x) < 1e-15 && std::fabs(nn.y - n.y) < 1e-15 && std::fabs(nn.z - n.z) < 1e-15 &&
         std::fabs(d) < 1e-9;
}

bool has_vertex(const cad::topo::Body& b, Point3 p) {
  return std::any_of(b.vertices.begin(), b.vertices.end(),
                     [p](const cad::topo::Vertex& v) { return v.alive && same_point(v.point, p); });
}

// floor and walls are exactly the faces from the tool's face 1 and faces 2.., ascending; every tool face
// is flipped.
bool roles_consistent(const o::PocketResult& r) {
  if (r.source.size() != r.body.faces.size()) return false;
  std::vector<std::uint32_t> fl, wa;
  for (std::uint32_t f = 0; f < r.source.size(); ++f) {
    if (r.source[f].which != 1) continue;
    if (!r.source[f].flipped) return false;
    if (r.source[f].face.index == 1) fl.push_back(f);
    if (r.source[f].face.index >= 2) wa.push_back(f);
    if (r.source[f].face.index == 0) return false;
  }
  return fl == r.floor && wa == r.walls;
}

// Each of the four wall planes (normal, a point on it) is the plane of exactly one face in walls.
bool walls_are(const o::PocketResult& r, const std::array<Vec3, 4>& n, const std::array<Point3, 4>& p) {
  if (r.walls.size() != 4u) return false;
  for (int k = 0; k < 4; ++k) {
    int hits = 0;
    for (const std::uint32_t f : r.walls) hits += face_plane(r.body, f, n[static_cast<std::size_t>(k)], p[static_cast<std::size_t>(k)]) ? 1 : 0;
    if (hits != 1) return false;
  }
  return true;
}

bool failed(const o::PocketResult& r, PocketError e) {
  return r.error == e && r.body.faces.empty() && r.body.vertices.empty() && r.source.empty() && r.floor.empty() &&
         r.walls.empty() && r.tool == o::PrismError::none && r.boolean == o::BooleanError::none;
}

}  // namespace

CAD_TEST(bracket_cable_slot) {
  const cad::topo::Body top = milled();
  CAD_REQUIRE(top.faces.size() == 6u);
  const o::PocketResult r = o::pocket(top, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(r.error == PocketError::none);
  CAD_CHECK(r.tool == o::PrismError::none && r.boolean == o::BooleanError::none);
  CAD_CHECK(valid(r.body) && volume_is(r.body, 114000.0 - 40.0 * 12.0 * 8.0));
  CAD_CHECK(r.body.vertices.size() == 16u && r.body.edges.size() == 24u && r.body.faces.size() == 11u);
  CAD_REQUIRE(roles_consistent(r) && r.floor.size() == 1u);
  // cable_slot.floor at Z = 11 (19 - 8), facing up; the walls face into the slot.
  CAD_CHECK(face_plane(r.body, r.floor[0], Vec3{0.0, 0.0, 1.0}, Point3{50.0, 30.0, 11.0}));
  CAD_CHECK(walls_are(r, {Vec3{1.0, 0.0, 0.0}, Vec3{-1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, -1.0, 0.0}},
                      {Point3{30.0, 30.0, 15.0}, Point3{70.0, 30.0, 15.0}, Point3{50.0, 24.0, 15.0},
                       Point3{50.0, 36.0, 15.0}}));
  for (const Point3 c : {Point3{30.0, 24.0, 11.0}, Point3{70.0, 24.0, 11.0}, Point3{70.0, 36.0, 11.0},
                         Point3{30.0, 36.0, 11.0}, Point3{30.0, 24.0, 19.0}, Point3{70.0, 36.0, 19.0}}) {
    CAD_CHECK(has_vertex(r.body, c));
  }
  // The walls come from the four sides of the tool, once each.
  std::vector<std::uint32_t> sides;
  for (const std::uint32_t f : r.walls) sides.push_back(r.source[f].face.index);
  std::sort(sides.begin(), sides.end());
  CAD_CHECK((sides == std::vector<std::uint32_t>{2, 3, 4, 5}));
}

CAD_TEST(directions) {
  struct Case {
    Vec3 access;
    std::array<double, 2> center, size;
    double depth, volume;
    std::array<Point3, 4> corners;  // the floor's corners, exactly (D-012 profile plane)
  };
  const double full = 100.0 * 60.0 * 20.0;
  const Case cases[] = {
      {Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, full - 3840.0,
       {Point3{30.0, 24.0, 12.0}, Point3{70.0, 24.0, 12.0}, Point3{70.0, 36.0, 12.0}, Point3{30.0, 36.0, 12.0}}},
      {Vec3{0.0, 0.0, -1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, full - 3840.0,
       {Point3{30.0, 24.0, 8.0}, Point3{70.0, 24.0, 8.0}, Point3{70.0, 36.0, 8.0}, Point3{30.0, 36.0, 8.0}}},
      {Vec3{1.0, 0.0, 0.0}, {30.0, 9.0}, {20.0, 6.0}, 10.0, full - 1200.0,
       {Point3{90.0, 20.0, 6.0}, Point3{90.0, 40.0, 6.0}, Point3{90.0, 40.0, 12.0}, Point3{90.0, 20.0, 12.0}}},
      {Vec3{-1.0, 0.0, 0.0}, {30.0, 9.0}, {20.0, 6.0}, 10.0, full - 1200.0,
       {Point3{10.0, 20.0, 6.0}, Point3{10.0, 40.0, 6.0}, Point3{10.0, 40.0, 12.0}, Point3{10.0, 20.0, 12.0}}},
      {Vec3{0.0, 1.0, 0.0}, {50.0, 9.0}, {20.0, 6.0}, 10.0, full - 1200.0,
       {Point3{40.0, 50.0, 6.0}, Point3{60.0, 50.0, 6.0}, Point3{60.0, 50.0, 12.0}, Point3{40.0, 50.0, 12.0}}},
      {Vec3{0.0, -1.0, 0.0}, {50.0, 9.0}, {20.0, 6.0}, 10.0, full - 1200.0,
       {Point3{40.0, 10.0, 6.0}, Point3{60.0, 10.0, 6.0}, Point3{60.0, 10.0, 12.0}, Point3{40.0, 10.0, 12.0}}},
  };
  for (const Case& c : cases) {
    const o::PocketResult r = o::pocket(block(), c.access, c.center, c.size, c.depth, kTol);
    CAD_REQUIRE(r.error == PocketError::none);
    CAD_CHECK(valid(r.body) && volume_is(r.body, c.volume) && r.body.faces.size() == 11u);
    CAD_REQUIRE(roles_consistent(r) && r.floor.size() == 1u && r.walls.size() == 4u);
    // The floor faces the way the tool came from and holds the four corners.
    const Point3 mid{(c.corners[0].x + c.corners[2].x) * 0.5, (c.corners[0].y + c.corners[2].y) * 0.5,
                     (c.corners[0].z + c.corners[2].z) * 0.5};
    CAD_CHECK(face_plane(r.body, r.floor[0], c.access, mid));
    for (const Point3 p : c.corners) CAD_CHECK(has_vertex(r.body, p));
  }
}

CAD_TEST(notches_and_slots) {
  const cad::topo::Body top = milled();
  // Over the x = 0 side: three walls (the fourth is outside the body).
  const o::PocketResult a = o::pocket(top, Vec3{0.0, 0.0, 1.0}, {0.0, 30.0}, {20.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(a.error == PocketError::none);
  CAD_CHECK(valid(a.body) && volume_is(a.body, 114000.0 - 10.0 * 12.0 * 8.0) && a.body.faces.size() == 10u);
  CAD_CHECK(roles_consistent(a) && a.floor.size() == 1u && a.walls.size() == 3u);
  // Over a corner: two walls.
  const o::PocketResult b = o::pocket(top, Vec3{0.0, 0.0, 1.0}, {0.0, 0.0}, {20.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(b.error == PocketError::none);
  CAD_CHECK(valid(b.body) && volume_is(b.body, 114000.0 - 10.0 * 6.0 * 8.0) && b.body.faces.size() == 9u);
  CAD_CHECK(roles_consistent(b) && b.floor.size() == 1u && b.walls.size() == 2u);
  // A slot across the whole width (y from -10 to 70): two walls.
  const o::PocketResult c = o::pocket(top, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 80.0}, 8.0, kTol);
  CAD_REQUIRE(c.error == PocketError::none);
  CAD_CHECK(valid(c.body) && volume_is(c.body, 114000.0 - 40.0 * 60.0 * 8.0) && c.body.faces.size() == 10u);
  CAD_CHECK(roles_consistent(c) && c.floor.size() == 1u && c.walls.size() == 2u);
  CAD_CHECK(face_plane(c.body, c.floor[0], Vec3{0.0, 0.0, 1.0}, Point3{50.0, 30.0, 11.0}));
}

CAD_TEST(pockets_in_pockets) {
  const o::PocketResult a = o::pocket(milled(), Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(a.error == PocketError::none);
  // Depth is from the body's top (19), so 12 puts this floor at 7, under the first floor (11).
  const o::PocketResult b = o::pocket(a.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {10.0, 6.0}, 12.0, kTol);
  CAD_REQUIRE(b.error == PocketError::none);
  CAD_CHECK(valid(b.body) && volume_is(b.body, 110160.0 - 10.0 * 6.0 * 4.0) && b.body.faces.size() == 16u);
  CAD_REQUIRE(roles_consistent(b) && b.floor.size() == 1u && b.walls.size() == 4u);
  CAD_CHECK(face_plane(b.body, b.floor[0], Vec3{0.0, 0.0, 1.0}, Point3{50.0, 30.0, 7.0}));
  // Across the first pocket, shallower: its floor comes out in two pieces, its walls in six.
  const o::PocketResult c = o::pocket(a.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {10.0, 30.0}, 4.0, kTol);
  CAD_REQUIRE(c.error == PocketError::none);
  CAD_CHECK(valid(c.body) && volume_is(c.body, 110160.0 - 10.0 * 18.0 * 4.0) && c.body.faces.size() == 19u);
  CAD_CHECK(roles_consistent(c) && c.floor.size() == 2u && c.walls.size() == 6u);
  // A second, separate pocket.
  const o::PocketResult d = o::pocket(a.body, Vec3{0.0, 0.0, 1.0}, {15.0, 30.0}, {10.0, 10.0}, 5.0, kTol);
  CAD_REQUIRE(d.error == PocketError::none);
  CAD_CHECK(valid(d.body) && volume_is(d.body, 110160.0 - 500.0) && d.body.faces.size() == 16u);
  CAD_CHECK(roles_consistent(d) && d.floor.size() == 1u && d.walls.size() == 4u);
}

CAD_TEST(refused) {
  const cad::topo::Body top = milled();
  // A wall in the plane of the x = 0 side, and a floor in the plane of an earlier floor: not generic.
  const o::PocketResult a = o::pocket(top, Vec3{0.0, 0.0, 1.0}, {10.0, 30.0}, {20.0, 12.0}, 8.0, kTol);
  CAD_CHECK(a.error == PocketError::boolean && a.boolean != o::BooleanError::none && a.body.faces.empty() &&
            a.source.empty() && a.floor.empty() && a.walls.empty() && a.tool == o::PrismError::none);
  const o::PocketResult first = o::pocket(top, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(first.error == PocketError::none);
  const o::PocketResult b = o::pocket(first.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {10.0, 6.0}, 8.0, kTol);
  CAD_CHECK(b.error == PocketError::boolean && b.boolean != o::BooleanError::none && b.body.faces.empty());
  // Missing the body altogether: nothing is cut.
  CAD_CHECK(failed(o::pocket(top, Vec3{0.0, 0.0, 1.0}, {500.0, 500.0}, {20.0, 12.0}, 8.0, kTol), PocketError::no_cut));
  CAD_CHECK(failed(o::pocket(top, Vec3{1.0, 0.0, 0.0}, {-50.0, 9.0}, {20.0, 6.0}, 8.0, kTol), PocketError::no_cut));
}

CAD_TEST(floor_in_a_void) {
  // A tunnel from +X (y 20..40, z 6..12, x 90..100), then a pocket from +Z whose floor (z = 9) lies in
  // the tunnel: the floor cuts nothing, the walls cut the material above the tunnel. Not no_cut.
  const o::PocketResult t = o::pocket(block(), Vec3{1.0, 0.0, 0.0}, {30.0, 9.0}, {20.0, 6.0}, 10.0, kTol);
  CAD_REQUIRE(t.error == PocketError::none);
  const o::PocketResult r = o::pocket(t.body, Vec3{0.0, 0.0, 1.0}, {95.0, 30.0}, {6.0, 10.0}, 11.0, kTol);
  CAD_REQUIRE(r.error == PocketError::none);
  CAD_CHECK(valid(r.body) && volume_is(r.body, 120000.0 - 1200.0 - 6.0 * 10.0 * 8.0));
  CAD_CHECK(roles_consistent(r) && r.floor.empty() && r.walls.size() == 4u);
}

CAD_TEST(helpers) {
  CAD_CHECK((o::detail::profile_axes(0) == std::array<std::uint8_t, 2>{1, 2}));
  CAD_CHECK((o::detail::profile_axes(1) == std::array<std::uint8_t, 2>{0, 2}));
  CAD_CHECK((o::detail::profile_axes(2) == std::array<std::uint8_t, 2>{0, 1}));
  CAD_CHECK(o::detail::profile_keeps_order(0, true) && !o::detail::profile_keeps_order(0, false));
  CAD_CHECK(!o::detail::profile_keeps_order(1, true) && o::detail::profile_keeps_order(1, false));
  CAD_CHECK(o::detail::profile_keeps_order(2, true) && !o::detail::profile_keeps_order(2, false));
}

CAD_TEST(errors) {
  const cad::topo::Body b = block();
  const Vec3 up{0.0, 0.0, 1.0};
  const std::array<double, 2> c{50.0, 30.0}, s{40.0, 12.0};
  CAD_CHECK(failed(o::pocket(b, up, c, s, 8.0, 0.0), PocketError::bad_tolerance));
  CAD_CHECK(failed(o::pocket(b, up, c, s, 8.0, kNaN), PocketError::bad_tolerance));
  for (const double d : {0.0, -0.0, -8.0, kNaN, kInf}) CAD_CHECK(failed(o::pocket(b, up, c, s, d, kTol), PocketError::bad_depth));
  CAD_CHECK(failed(o::pocket(b, Vec3{0.0, 0.0, 0.0}, c, s, 8.0, kTol), PocketError::bad_access));
  CAD_CHECK(failed(o::pocket(b, Vec3{0.0, 0.6, 0.8}, c, s, 8.0, kTol), PocketError::bad_access));
  for (const std::array<double, 2> bc : {std::array<double, 2>{kNaN, 30.0}, std::array<double, 2>{50.0, kInf},
                                         std::array<double, 2>{-kInf, 0.0}}) {
    CAD_CHECK(failed(o::pocket(b, up, bc, s, 8.0, kTol), PocketError::bad_profile));
  }
  for (const std::array<double, 2> bs : {std::array<double, 2>{0.0, 12.0}, std::array<double, 2>{40.0, -12.0},
                                         std::array<double, 2>{kNaN, 12.0}, std::array<double, 2>{40.0, kInf},
                                         std::array<double, 2>{40.0, -0.0}}) {
    CAD_CHECK(failed(o::pocket(b, up, c, bs, 8.0, kTol), PocketError::bad_profile));
  }
  CAD_CHECK(failed(o::pocket(cad::topo::Body{}, up, c, s, 8.0, kTol), PocketError::no_vertices));
  cad::topo::Body dead = b;
  for (cad::topo::Vertex& v : dead.vertices) v.alive = false;
  CAD_CHECK(failed(o::pocket(dead, up, c, s, 8.0, kTol), PocketError::no_vertices));
  CAD_CHECK(failed(o::pocket(b, up, c, s, 20.0, kTol), PocketError::too_deep));
  CAD_CHECK(failed(o::pocket(b, Vec3{-1.0, 0.0, 0.0}, c, s, 100.0, kTol), PocketError::too_deep));
  CAD_CHECK(failed(o::pocket(b, Vec3{0.0, 1.0, 0.0}, c, s, 75.0, kTol), PocketError::too_deep));
  // The order: tolerance, depth, access, profile, vertices, depth against the body.
  const Vec3 none{0.0, 0.0, 0.0};
  const std::array<double, 2> bad{kNaN, kNaN};
  CAD_CHECK(failed(o::pocket(cad::topo::Body{}, none, bad, bad, -1.0, 0.0), PocketError::bad_tolerance));
  CAD_CHECK(failed(o::pocket(cad::topo::Body{}, none, bad, bad, -1.0, kTol), PocketError::bad_depth));
  CAD_CHECK(failed(o::pocket(cad::topo::Body{}, none, bad, bad, 50.0, kTol), PocketError::bad_access));
  CAD_CHECK(failed(o::pocket(cad::topo::Body{}, up, bad, bad, 50.0, kTol), PocketError::bad_profile));
  CAD_CHECK(failed(o::pocket(cad::topo::Body{}, up, c, s, 50.0, kTol), PocketError::no_vertices));
}
