// make_prism_simple_test.cpp — acceptance tests for T-078: make_prism rejects a base that crosses or
// touches itself (PrismError::self_intersecting, with the first offending pair of base edges in
// PrismBuild::crossing), tested after not_planar and before flat.
//
// - crossing, touching and figure-eight bases in the plane z = 0 (where the projection is exact):
//   the error and the same pair cad::math::first_self_intersection gives for the 2D points;
// - a crossing base in a tilted, translated plane: the error and the pair;
// - simple non-convex bases (L shape, star, a straight run of three points) still build;
// - the error order around the new check; crossing is {0, 0} on success and on every other error.
#include "cad/math/polygon2.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <vector>

namespace o = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using Pts = std::vector<Point3>;

namespace {

const double kTol = 1e-7;

Pts flat(const std::vector<Point2>& p) {
  Pts r;
  for (const Point2& q : p) r.push_back(Point3{q.x, q.y, 0.0});
  return r;
}

bool pair_is(const o::PrismBuild& r, std::size_t i, std::size_t j) {
  return r.error == o::PrismError::self_intersecting && r.crossing.i == i && r.crossing.j == j;
}

bool no_pair(const o::PrismBuild& r) { return r.crossing.i == 0 && r.crossing.j == 0; }

bool empty_body(const cad::topo::Body& b) {
  return b.vertices.empty() && b.edges.empty() && b.faces.empty() && b.planes.empty() && b.lines.empty();
}

// Expects make_prism to report exactly the pair the 2D test reports for p (lifted to z = 0), with the
// height chosen along the side p turns anticlockwise about (so only the crossing can fail).
void expect_same_pair(const std::vector<Point2>& p, double hz) {
  const std::optional<cad::math::EdgePair> want = cad::math::first_self_intersection(p);
  CAD_CHECK(want.has_value());
  if (!want) return;
  const o::PrismBuild r = o::make_prism(flat(p), Vec3{0, 0, hz}, kTol);
  CAD_CHECK(pair_is(r, want->i, want->j));
  CAD_CHECK(empty_body(r.body));
}

}  // namespace

CAD_TEST(crossing_bases_in_z0) {
  // An uneven bow tie (the fan normal is (0, 0, -2): it turns clockwise about +z, so the height
  // goes down): edges 0 and 2 cross.
  expect_same_pair({{0, 0}, {2, 2}, {2, 0}, {0, 1}}, -1.0);
  CAD_CHECK(pair_is(o::make_prism(flat({{0, 0}, {2, 2}, {2, 0}, {0, 1}}), Vec3{0, 0, -1}, kTol), 0, 2));
  // A vertex on a non-adjacent edge: vertex 3 (1, 0) on edge 0.
  expect_same_pair({{0, 0}, {2, 0}, {2, 2}, {1, 0}, {0, 2}}, 1.0);
  CAD_CHECK(pair_is(o::make_prism(flat({{0, 0}, {2, 0}, {2, 2}, {1, 0}, {0, 2}}), Vec3{0, 0, 1}, kTol), 0, 2));
  // A figure eight through a repeated point (vertices 1 and 4 are both (1, 1)) with unequal lobes.
  expect_same_pair({{0, 0}, {1, 1}, {3, 0}, {3, 3}, {1, 1}, {0, 2}}, 1.0);
  // A pentagram (points in star order): the first crossing pair, whatever it is, as the 2D test says.
  std::vector<Point2> star;
  for (int k = 0; k < 5; ++k) {
    const double a = 2.0 * std::numbers::pi * (2 * k % 5) / 5.0;
    star.push_back(Point2{std::cos(a), std::sin(a)});
  }
  expect_same_pair(star, 1.0);
  // Edge 1 (3,0)-(3,2) and edge 4 (1,1)-(4,1) cross at (3,1).
  CAD_CHECK(pair_is(
      o::make_prism(flat({{0, 0}, {3, 0}, {3, 2}, {2, 2}, {1, 1}, {4, 1}, {4, 3}, {0, 3}}), Vec3{0, 0, 1}, kTol), 1, 4));
}

CAD_TEST(crossing_base_tilted) {
  // The last case above, carried into the plane through c with unit axes x and y (normal cross(x, y))
  // and swept along that normal with a slant: the same pair.
  const Vec3 x = *cad::math::normalized(Vec3{1, 2, 2}, 0.0);
  const Vec3 y = *cad::math::normalized(cad::math::cross(Vec3{-2, 1, 3}, x), 0.0);
  const Vec3 nz = cad::math::cross(x, y);
  const Point3 c{100, -200, 300};
  Pts base;
  for (const Point2 q : std::vector<Point2>{{0, 0}, {3, 0}, {3, 2}, {2, 2}, {1, 1}, {4, 1}, {4, 3}, {0, 3}})
    base.push_back(c + x * q.x + y * q.y);
  const o::PrismBuild r = o::make_prism(base, nz * 2.0 + x * 0.5, kTol);
  CAD_CHECK(pair_is(r, 1, 4));
  CAD_CHECK(empty_body(r.body));
  // An L shape in the same plane is simple: it builds.
  base.clear();
  for (const Point2 q : std::vector<Point2>{{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}})
    base.push_back(c + x * q.x + y * q.y);
  const o::PrismBuild ok = o::make_prism(base, nz * 2.0 + x * 0.5, kTol);
  CAD_CHECK(ok.error == o::PrismError::none);
  CAD_CHECK(no_pair(ok));
  CAD_CHECK(cad::topo::check_topology(ok.body).empty());
  CAD_CHECK(cad::topo::check_geometry(ok.body).empty());
}

CAD_TEST(simple_bases_still_build) {
  const std::vector<std::vector<Point2>> bases{
      {{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}},          // L shape
      {{0, 0}, {1, 0}, {2, 0}, {2, 1}, {0, 1}},                  // a straight run of three points
      {{0, 0}, {4, 0}, {4, 4}, {3, 4}, {3, 1}, {1, 1}, {1, 4}, {0, 4}},  // U shape, prongs close
  };
  for (const auto& p : bases) {
    const o::PrismBuild r = o::make_prism(flat(p), Vec3{0, 0, 1}, kTol);
    CAD_CHECK(r.error == o::PrismError::none);
    CAD_CHECK(no_pair(r));
    CAD_CHECK(cad::topo::check_topology(r.body).empty());
    CAD_CHECK(cad::topo::check_geometry(r.body).empty());
  }
  std::vector<Point2> star;
  for (int k = 0; k < 14; ++k) {
    const double a = 2.0 * std::numbers::pi * k / 14.0, rr = k % 2 == 0 ? 3.0 : 0.5;
    star.push_back(Point2{rr * std::cos(a), rr * std::sin(a)});
  }
  CAD_CHECK(o::make_prism(flat(star), Vec3{0, 0, 1}, kTol).error == o::PrismError::none);
}

CAD_TEST(error_order) {
  const std::vector<Point2> bow{{0, 0}, {2, 2}, {2, 0}, {0, 1}};  // turns clockwise about +z
  // Crossing and not planar: not_planar comes first.
  Pts p = flat(bow);
  p[3].z = 0.5;
  const o::PrismBuild a = o::make_prism(p, Vec3{0, 0, -1}, kTol);
  CAD_CHECK(a.error == o::PrismError::not_planar);
  CAD_CHECK(no_pair(a));
  // Crossing and flat: self_intersecting comes first.
  CAD_CHECK(pair_is(o::make_prism(flat(bow), Vec3{1, 0, 0}, kTol), 0, 2));
  // Crossing and clockwise (the height goes up, against the turning direction): self_intersecting.
  CAD_CHECK(pair_is(o::make_prism(flat(bow), Vec3{0, 0, 1}, kTol), 0, 2));
  // Crossing and a degenerate edge: degenerate_base comes first.
  const o::PrismBuild d = o::make_prism(flat({{0, 0}, {2, 2}, {2, 2}, {2, 0}, {0, 1}}), Vec3{0, 0, -1}, kTol);
  CAD_CHECK(d.error == o::PrismError::degenerate_base);
  CAD_CHECK(no_pair(d));
  // Other errors leave crossing at {0, 0}.
  const o::PrismBuild f = o::make_prism(flat({{0, 0}, {1, 0}, {1, 1}, {0, 1}}), Vec3{1, 0, 0}, kTol);
  CAD_CHECK(f.error == o::PrismError::flat);
  CAD_CHECK(no_pair(f));
  const o::PrismBuild cw = o::make_prism(flat({{0, 0}, {0, 1}, {1, 1}, {1, 0}}), Vec3{0, 0, 1}, kTol);
  CAD_CHECK(cw.error == o::PrismError::clockwise);
  CAD_CHECK(no_pair(cw));
}
