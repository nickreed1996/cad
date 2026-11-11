// volume_test.cpp — acceptance tests for T-077: cad::topo::polyhedron_volume in cad/topo/volume.hpp,
// the enclosed volume of a body with planar faces and straight edges, from its loops' vertex rings.
//
// - the unit tetrahedron and cube fixtures, and make_prism boxes and random prisms (straight and
//   slanted, convex and star-shaped bases): the expected volume, base area times height along the
//   base normal;
// - a body far from the origin gives the same volume (the reference point is the first live vertex,
//   not the origin), and a dead vertex is not the reference point;
// - a live face that is not a plane or a live edge that is not a line gives std::nullopt; dead faces
//   and edges are ignored;
// - every loop of a face counts, not only the first.
#include "cad/topo/volume.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/euler.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <random>
#include <vector>

namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using Pts = std::vector<Point3>;

namespace {

const double kTol = 1e-7;

bool near(std::optional<double> got, double want, double rel) {
  return got.has_value() && std::fabs(*got - want) <= rel * std::fabs(want);
}

struct Rng {
  std::mt19937 g;
  explicit Rng(unsigned seed) : g(seed) {}
  double operator()(double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); }
};

Vec3 unit(Rng& rng) {
  for (;;)
    if (const auto u = cad::math::normalized(Vec3{rng(-1, 1), rng(-1, 1), rng(-1, 1)}, 0.1)) return *u;
}

// The cube [0,1]^3 + offset, with vertex 0 an extra point `extra` that no face uses (and that the
// caller may kill); the cube's corners are vertices 1 .. 8.
t::Body offset_cube(Vec3 offset, Point3 extra) {
  Pts p{extra};
  for (const Point3 q : {Point3{0, 0, 0}, Point3{1, 0, 0}, Point3{1, 1, 0}, Point3{0, 1, 0}, Point3{0, 0, 1},
                         Point3{1, 0, 1}, Point3{1, 1, 1}, Point3{0, 1, 1}})
    p.push_back(q + offset);
  return topo_test::build_polyhedron(
      p, {{1, 4, 3, 2}, {5, 6, 7, 8}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 4, 8, 7}, {4, 1, 5, 8}}, kTol);
}

}  // namespace

CAD_TEST(fixtures) {
  CAD_CHECK(near(t::polyhedron_volume(topo_test::tetrahedron(kTol)), 1.0 / 6.0, 1e-15));
  CAD_CHECK(near(t::polyhedron_volume(topo_test::cube(kTol)), 1.0, 1e-15));
}

CAD_TEST(prisms) {
  const cad::ops::PrismBuild box =
      cad::ops::make_prism({{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}}, Vec3{0, 0, 3}, kTol);
  CAD_CHECK(box.error == cad::ops::PrismError::none);
  CAD_CHECK(near(t::polyhedron_volume(box.body), 6.0, 1e-15));
  // Slanted: the same volume (base area times the height's component along the normal).
  const cad::ops::PrismBuild slant =
      cad::ops::make_prism({{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}}, Vec3{5, -4, 3}, kTol);
  CAD_CHECK(near(t::polyhedron_volume(slant.body), 6.0, 1e-14));
  Rng rng(7701);
  for (int trial = 0; trial < 100; ++trial) {
    const std::size_t n = 3 + static_cast<std::size_t>(trial % 17);
    const Vec3 nz = unit(rng);
    Vec3 x{0, 0, 0};
    for (;;) {
      if (const auto u = cad::math::normalized(cad::math::cross(nz, unit(rng)), 0.1)) {
        x = *u;
        break;
      }
    }
    const Vec3 y = cad::math::cross(nz, x);
    const Point3 c{rng(-50, 50), rng(-50, 50), rng(-50, 50)};
    const bool star = trial % 2 == 1 && n % 2 == 0;
    Pts base;
    double area = 0.0;  // the polygon's area from its 2D coordinates (shoelace)
    std::vector<double> u, v;
    for (std::size_t k = 0; k < n; ++k) {
      const double a = 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
      const double r = star ? (k % 2 == 0 ? 3.0 : 1.0) : 2.0;
      u.push_back(r * std::cos(a));
      v.push_back(r * std::sin(a));
      base.push_back(c + x * u.back() + y * v.back());
    }
    for (std::size_t k = 0; k < n; ++k) area += u[k] * v[(k + 1) % n] - u[(k + 1) % n] * v[k];
    area *= 0.5;
    const double hn = rng(0.5, 5);
    const Vec3 h = nz * hn + x * rng(-2, 2) + y * rng(-2, 2);
    const cad::ops::PrismBuild p = cad::ops::make_prism(base, h, kTol);
    CAD_CHECK(p.error == cad::ops::PrismError::none);
    CAD_CHECK(near(t::polyhedron_volume(p.body), area * hn, 1e-11));
  }
}

CAD_TEST(far_from_origin) {
  // The reference point is the first live vertex: exact differences of nearby large coordinates.
  const Vec3 far{1e8, -3e8, 7e8};
  t::Body b = offset_cube(far, Point3{0, 0, 0} + far);
  CAD_CHECK(near(t::polyhedron_volume(b), 1.0, 1e-15));
  // Vertex 0 is dead and very far away: it must not be the reference point.
  t::Body d = offset_cube(far, Point3{1e15, 1e15, -1e15});
  t::at(d, t::VertexId{0}).alive = false;
  CAD_CHECK(near(t::polyhedron_volume(d), 1.0, 1e-15));
  // The same cube at the origin, for comparison.
  CAD_CHECK(near(t::polyhedron_volume(offset_cube(Vec3{0, 0, 0}, Point3{0, 0, 0})), 1.0, 1e-15));
}

CAD_TEST(not_polyhedral) {
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{3}).surface = t::SurfaceRef{t::SurfaceKind::cylinder, 0};
    CAD_CHECK(!t::polyhedron_volume(b).has_value());
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{5}).surface = t::SurfaceRef{};
    CAD_CHECK(!t::polyhedron_volume(b).has_value());
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::EdgeId{11}).curve = t::CurveRef{t::CurveKind::circle, 0};
    CAD_CHECK(!t::polyhedron_volume(b).has_value());
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::EdgeId{0}).curve = t::CurveRef{};
    CAD_CHECK(!t::polyhedron_volume(b).has_value());
  }
}

CAD_TEST(dead_records_ignored) {
  // A dead copy of face 1 (same loop; it does not contain the reference point, so counting it would
  // change the sum) on a cylinder, and a dead edge on a circle: both ignored.
  t::Body b = topo_test::cube(kTol);
  t::Face f = t::at(b, t::FaceId{1});
  f.alive = false;
  f.surface = t::SurfaceRef{t::SurfaceKind::cylinder, 0};
  t::add(b, f);
  t::Edge e = t::at(b, t::EdgeId{0});
  e.alive = false;
  e.curve = t::CurveRef{t::CurveKind::circle, 0};
  t::add(b, e);
  CAD_CHECK(near(t::polyhedron_volume(b), 1.0, 1e-15));
}

CAD_TEST(every_loop_counts) {
  // kfmrh moves the cube's top ring (face 1) into the bottom face (face 0) as its second loop. The
  // rings are unchanged, so the volume is still 1; only the first loop of face 0 would give 0.
  t::Body b = topo_test::cube(kTol);
  CAD_CHECK(t::kfmrh(b, t::FaceId{0}, t::FaceId{1}).has_value());
  CAD_CHECK(t::at(b, t::at(b, t::FaceId{0}).first_loop).next.valid());
  CAD_CHECK(near(t::polyhedron_volume(b), 1.0, 1e-15));
}
