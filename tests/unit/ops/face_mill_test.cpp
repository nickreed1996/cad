// face_mill_test.cpp — acceptance tests for T-123: face_mill in cad/ops/face_mill.hpp.
//
// - the SPEC §0 bracket: stock 100 x 60 x 20 milled 1 from +Z gives the block up to Z = 19, its floor
//   the one face at Z = 19 facing +Z, the other faces from the stock's bottom and sides;
// - all six access directions; two face mills in a row; an L-shaped body (floor over part of the body,
//   the step removed, a cut from +X); a coplanar cut refused by the boolean;
// - the slab (detail::margin: the largest extent; detail::slab_box: the cut side at the depth) and the
//   access check (detail::access_axis);
// - errors in order: bad_tolerance, bad_depth, bad_access, no_vertices, too_deep; failure fields empty.
#include "cad/ops/face_mill.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "cad/math/box3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace o = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using o::FaceMillError;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNaN = std::numeric_limits<double>::quiet_NaN();

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool same_point(Point3 a, Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

cad::topo::Body block(double x, double y, double z) {
  const o::PrismBuild p = o::make_prism(
      {Point3{0.0, 0.0, 0.0}, Point3{x, 0.0, 0.0}, Point3{x, y, 0.0}, Point3{0.0, y, 0.0}}, Vec3{0.0, 0.0, z}, kTol);
  return p.body;
}

// The L: x in [0, 100], y in [0, 30]; z in [0, 10] everywhere and up to 20 over x in [0, 50].
cad::topo::Body ell() {
  const o::PrismBuild p = o::make_prism({Point3{0.0, 0.0, 0.0}, Point3{0.0, 0.0, 20.0}, Point3{50.0, 0.0, 20.0},
                                         Point3{50.0, 0.0, 10.0}, Point3{100.0, 0.0, 10.0}, Point3{100.0, 0.0, 0.0}},
                                        Vec3{0.0, 30.0, 0.0}, kTol);
  return p.body;
}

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

// The result's floor is exactly the faces whose source is the slab, in ascending order, and there is at
// least one.
bool floor_consistent(const o::FaceMillResult& r) {
  if (r.source.size() != r.body.faces.size() || r.floor.empty()) return false;
  std::vector<std::uint32_t> want;
  for (std::uint32_t f = 0; f < r.source.size(); ++f) {
    if (r.source[f].which == 1) want.push_back(f);
  }
  return want == r.floor;
}

bool failed(const o::FaceMillResult& r, FaceMillError e) {
  return r.error == e && r.body.faces.empty() && r.body.vertices.empty() && r.source.empty() && r.floor.empty() &&
         r.slab == o::PrismError::none && r.boolean == o::BooleanError::none;
}

}  // namespace

CAD_TEST(bracket_top_face) {
  const cad::topo::Body stock = block(100.0, 60.0, 20.0);
  const o::FaceMillResult r = o::face_mill(stock, Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(r.error == FaceMillError::none);
  CAD_CHECK(r.slab == o::PrismError::none && r.boolean == o::BooleanError::none);
  CAD_CHECK(valid(r.body));
  CAD_CHECK(volume_is(r.body, 100.0 * 60.0 * 19.0));
  CAD_CHECK(r.body.vertices.size() == 8u && r.body.edges.size() == 12u && r.body.faces.size() == 6u);
  CAD_REQUIRE(floor_consistent(r));
  CAD_REQUIRE(r.floor.size() == 1u);
  const std::uint32_t fl = r.floor[0];
  // The floor: the slab's bottom (make_prism face 1), flipped, at Z = 19 facing +Z.
  CAD_CHECK(r.source[fl].face.index == 1u && r.source[fl].flipped);
  CAD_CHECK(face_plane(r.body, fl, Vec3{0.0, 0.0, 1.0}, Point3{50.0, 30.0, 19.0}));
  // The other five faces: the stock's bottom and its four sides, once each, not flipped; the top is gone.
  std::vector<std::uint32_t> from_stock;
  for (std::uint32_t f = 0; f < 6; ++f) {
    if (f == fl) continue;
    CAD_CHECK(r.source[f].which == 0u && !r.source[f].flipped);
    from_stock.push_back(r.source[f].face.index);
  }
  std::sort(from_stock.begin(), from_stock.end());
  CAD_CHECK((from_stock == std::vector<std::uint32_t>{1, 2, 3, 4, 5}));
  // Every corner is exact: x in {0, 100}, y in {0, 60}, z in {0, 19}.
  for (const cad::topo::Vertex& v : r.body.vertices) {
    CAD_CHECK((same(v.point.x, 0.0) || same(v.point.x, 100.0)) && (same(v.point.y, 0.0) || same(v.point.y, 60.0)) &&
              (same(v.point.z, 0.0) || same(v.point.z, 19.0)));
  }
}

CAD_TEST(directions) {
  struct Case {
    Vec3 access;
    double volume;  // 100 x 60 x 20 less the slab of depth 2.5
    Point3 on_floor;
  };
  const double full = 100.0 * 60.0 * 20.0;
  for (const Case c : {Case{Vec3{0.0, 0.0, 1.0}, full - 100.0 * 60.0 * 2.5, Point3{50.0, 30.0, 17.5}},
                       Case{Vec3{0.0, 0.0, -1.0}, full - 100.0 * 60.0 * 2.5, Point3{50.0, 30.0, 2.5}},
                       Case{Vec3{1.0, 0.0, 0.0}, full - 60.0 * 20.0 * 2.5, Point3{97.5, 30.0, 10.0}},
                       Case{Vec3{-1.0, 0.0, 0.0}, full - 60.0 * 20.0 * 2.5, Point3{2.5, 30.0, 10.0}},
                       Case{Vec3{0.0, 1.0, 0.0}, full - 100.0 * 20.0 * 2.5, Point3{50.0, 57.5, 10.0}},
                       Case{Vec3{0.0, -1.0, 0.0}, full - 100.0 * 20.0 * 2.5, Point3{50.0, 2.5, 10.0}},
                       Case{Vec3{-0.0, 0.0, 1.0}, full - 100.0 * 60.0 * 2.5, Point3{50.0, 30.0, 17.5}}}) {
    const o::FaceMillResult r = o::face_mill(block(100.0, 60.0, 20.0), c.access, 2.5, kTol);
    CAD_REQUIRE(r.error == FaceMillError::none);
    CAD_CHECK(valid(r.body) && volume_is(r.body, c.volume) && r.body.faces.size() == 6u);
    CAD_REQUIRE(floor_consistent(r) && r.floor.size() == 1u);
    // The floor faces the way the tool came from.
    CAD_CHECK(face_plane(r.body, r.floor[0], c.access, c.on_floor));
  }
}

CAD_TEST(twice) {
  const o::FaceMillResult a = o::face_mill(block(100.0, 60.0, 20.0), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(a.error == FaceMillError::none);
  const o::FaceMillResult b = o::face_mill(a.body, Vec3{0.0, 0.0, 1.0}, 2.0, kTol);
  CAD_REQUIRE(b.error == FaceMillError::none);
  CAD_CHECK(valid(b.body) && volume_is(b.body, 100.0 * 60.0 * 17.0) && b.body.faces.size() == 6u);
  CAD_REQUIRE(floor_consistent(b) && b.floor.size() == 1u);
  CAD_CHECK(face_plane(b.body, b.floor[0], Vec3{0.0, 0.0, 1.0}, Point3{50.0, 30.0, 17.0}));
  // Then from the side: the body is 17 tall now.
  const o::FaceMillResult c = o::face_mill(b.body, Vec3{-1.0, 0.0, 0.0}, 4.0, kTol);
  CAD_REQUIRE(c.error == FaceMillError::none);
  CAD_CHECK(valid(c.body) && volume_is(c.body, 96.0 * 60.0 * 17.0));
  CAD_REQUIRE(floor_consistent(c) && c.floor.size() == 1u);
  CAD_CHECK(face_plane(c.body, c.floor[0], Vec3{-1.0, 0.0, 0.0}, Point3{4.0, 30.0, 8.5}));
}

CAD_TEST(ell_body) {
  const cad::topo::Body l = ell();
  CAD_REQUIRE(valid(l) && volume_is(l, 45000.0));
  // From +Z, 5 deep: only the tall half is cut; the floor is at Z = 15 over x in [0, 50].
  const o::FaceMillResult a = o::face_mill(l, Vec3{0.0, 0.0, 1.0}, 5.0, kTol);
  CAD_REQUIRE(a.error == FaceMillError::none);
  CAD_CHECK(valid(a.body) && volume_is(a.body, 45000.0 - 50.0 * 30.0 * 5.0) && a.body.faces.size() == 8u);
  CAD_REQUIRE(floor_consistent(a) && a.floor.size() == 1u);
  CAD_CHECK(face_plane(a.body, a.floor[0], Vec3{0.0, 0.0, 1.0}, Point3{25.0, 15.0, 15.0}));
  // 15 deep: below the step, the whole top goes; a block 100 x 30 x 5 is left.
  const o::FaceMillResult b = o::face_mill(l, Vec3{0.0, 0.0, 1.0}, 15.0, kTol);
  CAD_REQUIRE(b.error == FaceMillError::none);
  CAD_CHECK(valid(b.body) && volume_is(b.body, 100.0 * 30.0 * 5.0) && b.body.faces.size() == 6u);
  CAD_REQUIRE(floor_consistent(b) && b.floor.size() == 1u);
  CAD_CHECK(face_plane(b.body, b.floor[0], Vec3{0.0, 0.0, 1.0}, Point3{50.0, 15.0, 5.0}));
  // From +X, 30 deep: only the low half reaches x = 70.
  const o::FaceMillResult c = o::face_mill(l, Vec3{1.0, 0.0, 0.0}, 30.0, kTol);
  CAD_REQUIRE(c.error == FaceMillError::none);
  CAD_CHECK(valid(c.body) && volume_is(c.body, 45000.0 - 30.0 * 30.0 * 10.0));
  CAD_REQUIRE(floor_consistent(c) && c.floor.size() == 1u);
  CAD_CHECK(face_plane(c.body, c.floor[0], Vec3{1.0, 0.0, 0.0}, Point3{70.0, 15.0, 5.0}));
  // 10 deep from +Z: the cut is in the plane of the step, which phase 1 booleans refuse.
  const o::FaceMillResult d = o::face_mill(l, Vec3{0.0, 0.0, 1.0}, 10.0, kTol);
  CAD_CHECK(d.error == FaceMillError::boolean && d.boolean != o::BooleanError::none && d.body.faces.empty() &&
            d.source.empty() && d.floor.empty() && d.slab == o::PrismError::none);
}

CAD_TEST(slab_and_access) {
  const cad::math::Box3 box{Point3{0.0, 0.0, 0.0}, Point3{100.0, 60.0, 20.0}};
  // The margin is the largest extent (100); the cut side sits at the depth from the accessed side.
  const cad::math::Box3 a = o::detail::slab_box(box, 2, true, 1.0);
  CAD_CHECK(same_point(a.lo, Point3{-100.0, -100.0, 19.0}) && same_point(a.hi, Point3{200.0, 160.0, 120.0}));
  const cad::math::Box3 b = o::detail::slab_box(box, 0, false, 3.0);
  CAD_CHECK(same_point(b.lo, Point3{-100.0, -100.0, -100.0}) && same_point(b.hi, Point3{3.0, 160.0, 120.0}));
  const cad::math::Box3 c = o::detail::slab_box(box, 1, true, 0.5);
  CAD_CHECK(same_point(c.lo, Point3{-100.0, 59.5, -100.0}) && same_point(c.hi, Point3{200.0, 160.0, 120.0}));
  const cad::math::Box3 tall{Point3{-1.0, 2.0, -50.0}, Point3{1.0, 3.0, 25.0}};
  const cad::math::Box3 d = o::detail::slab_box(tall, 2, false, 5.0);
  CAD_CHECK(same_point(d.lo, Point3{-76.0, -73.0, -125.0}) && same_point(d.hi, Point3{76.0, 78.0, -45.0}));
  // The margin alone: the largest extent, whichever axis it is on.
  CAD_CHECK(same(o::detail::margin(box), 100.0) && same(o::detail::margin(tall), 75.0));
  CAD_CHECK(same(o::detail::margin(cad::math::Box3{Point3{0.0, -7.0, 1.0}, Point3{2.0, 1.0, 3.0}}), 8.0));
  CAD_CHECK(same(o::detail::margin(cad::math::Box3{Point3{0.0, 0.0, 0.0}, Point3{2.0, 1.0, 3.5}}), 3.5));
  // The access check.
  std::uint8_t axis = 9;
  bool positive = true;
  CAD_CHECK(o::detail::access_axis(Vec3{0.0, -1.0, 0.0}, axis, positive) && axis == 1u && !positive);
  CAD_CHECK(o::detail::access_axis(Vec3{-0.0, 0.0, 1.0}, axis, positive) && axis == 2u && positive);
  CAD_CHECK(o::detail::access_axis(Vec3{1.0, -0.0, 0.0}, axis, positive) && axis == 0u && positive);
  for (const Vec3 v : {Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 2.0}, Vec3{0.0, 0.0, 0.5}, Vec3{1.0, 1.0, 0.0},
                       Vec3{kNaN, 0.0, 1.0}, Vec3{0.0, 1e-300, 1.0}, Vec3{0.0, 0.0, kInf}, Vec3{-1.0, 0.0, -1.0},
                       Vec3{0.0, 0.0, 1.0 + 2.2e-16}}) {
    CAD_CHECK(!o::detail::access_axis(v, axis, positive));
  }
}

CAD_TEST(errors) {
  const cad::topo::Body stock = block(100.0, 60.0, 20.0);
  const Vec3 up{0.0, 0.0, 1.0};
  CAD_CHECK(failed(o::face_mill(stock, up, 1.0, 0.0), FaceMillError::bad_tolerance));
  CAD_CHECK(failed(o::face_mill(stock, up, 1.0, kNaN), FaceMillError::bad_tolerance));
  CAD_CHECK(failed(o::face_mill(stock, up, 1.0, kInf), FaceMillError::bad_tolerance));
  for (const double d : {0.0, -0.0, -1.0, kNaN, kInf, -kInf}) {
    CAD_CHECK(failed(o::face_mill(stock, up, d, kTol), FaceMillError::bad_depth));
  }
  CAD_CHECK(failed(o::face_mill(stock, Vec3{0.0, 0.0, 0.0}, 1.0, kTol), FaceMillError::bad_access));
  CAD_CHECK(failed(o::face_mill(stock, Vec3{0.0, 0.6, 0.8}, 1.0, kTol), FaceMillError::bad_access));
  CAD_CHECK(failed(o::face_mill(cad::topo::Body{}, up, 1.0, kTol), FaceMillError::no_vertices));
  cad::topo::Body dead = stock;
  for (cad::topo::Vertex& v : dead.vertices) v.alive = false;
  CAD_CHECK(failed(o::face_mill(dead, up, 1.0, kTol), FaceMillError::no_vertices));
  // too_deep: the depth must be less than the body's extent along the access axis.
  CAD_CHECK(failed(o::face_mill(stock, up, 20.0, kTol), FaceMillError::too_deep));
  CAD_CHECK(failed(o::face_mill(stock, up, 25.0, kTol), FaceMillError::too_deep));
  CAD_CHECK(failed(o::face_mill(stock, Vec3{1.0, 0.0, 0.0}, 100.0, kTol), FaceMillError::too_deep));
  CAD_CHECK(failed(o::face_mill(stock, Vec3{0.0, -1.0, 0.0}, 60.0, kTol), FaceMillError::too_deep));
  CAD_CHECK(failed(o::face_mill(stock, up, 1e300, kTol), FaceMillError::too_deep));
  const o::FaceMillResult deep = o::face_mill(stock, Vec3{0.0, -1.0, 0.0}, 59.0, kTol);
  CAD_CHECK(deep.error == FaceMillError::none && volume_is(deep.body, 100.0 * 1.0 * 20.0));
  // The order: tolerance, depth, access, vertices, depth against the body.
  CAD_CHECK(failed(o::face_mill(cad::topo::Body{}, Vec3{0.0, 0.0, 0.0}, -1.0, 0.0), FaceMillError::bad_tolerance));
  CAD_CHECK(failed(o::face_mill(cad::topo::Body{}, Vec3{0.0, 0.0, 0.0}, -1.0, kTol), FaceMillError::bad_depth));
  CAD_CHECK(failed(o::face_mill(cad::topo::Body{}, Vec3{0.0, 0.0, 0.0}, 50.0, kTol), FaceMillError::bad_access));
  CAD_CHECK(failed(o::face_mill(cad::topo::Body{}, up, 50.0, kTol), FaceMillError::no_vertices));
}
