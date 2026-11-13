// make_stock_test.cpp — acceptance tests for T-121: make_stock and stock_face_role in cad/ops/stock.hpp.
//
// - the SPEC §0 block 100 x 60 x 20: valid topology and geometry, volume, the eight corners, every face's
//   outward normal and the plane it lies in, matching the role table;
// - the body equals make_prism on the documented base and height, record for record (D-004);
// - other sizes: tiny, large, non-integer; the tolerance is the body's;
// - errors in order: bad_size (axis, NaN, infinities, zero, negative zero, negative), bad_tolerance,
//   too_thin (axis, the 2 * tol boundary); body empty on error;
// - the role table, including faces outside the stock.
#include "cad/ops/stock.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string_view>
#include <vector>

#include "cad/ops/prism.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace o = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using o::StockError;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNaN = std::numeric_limits<double>::quiet_NaN();

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool same_point(Point3 a, Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

bool same_vec(Vec3 a, Vec3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

bool empty_body(const cad::topo::Body& b) {
  return b.vertices.empty() && b.edges.empty() && b.faces.empty() && b.planes.empty() && b.lines.empty();
}

bool fails(std::array<double, 3> size, double tol, StockError e, std::uint8_t axis) {
  const o::StockBuild r = o::make_stock(size, tol);
  return r.error == e && r.axis == axis && r.prism == o::PrismError::none && empty_body(r.body);
}

// Whether the plane of face f has outward normal n and passes through point p (|dot(p - origin, n)|
// within 1e-12 of 0).
bool face_plane(const cad::topo::Body& b, std::uint32_t f, Vec3 n, Point3 p) {
  const cad::topo::Face& face = b.faces[f];
  const cad::geom::Plane& pl = b.planes[face.surface.index];
  const Vec3 nn = face.reversed ? -pl.normal : pl.normal;
  const double d = cad::math::dot(p - pl.origin, nn);
  return std::fabs(nn.x - n.x) < 1e-15 && std::fabs(nn.y - n.y) < 1e-15 && std::fabs(nn.z - n.z) < 1e-15 &&
         std::fabs(d) < 1e-12;
}

}  // namespace

CAD_TEST(bracket_stock) {
  const o::StockBuild r = o::make_stock({100.0, 60.0, 20.0}, kTol);
  CAD_REQUIRE(r.error == StockError::none);
  CAD_CHECK(r.axis == 0u && r.prism == o::PrismError::none);
  const cad::topo::Body& b = r.body;
  CAD_CHECK(cad::topo::check_topology(b).empty());
  CAD_CHECK(cad::topo::check_geometry(b).empty());
  CAD_CHECK(b.vertices.size() == 8u && b.edges.size() == 12u && b.faces.size() == 6u);
  const std::optional<double> v = cad::topo::polyhedron_volume(b);
  CAD_REQUIRE(v.has_value());
  CAD_CHECK(std::fabs(*v - 120000.0) < 1e-6);
  // The corners, exactly: the base in order, then the top in order (make_prism's vertex order).
  const Point3 corners[8] = {{0.0, 0.0, 0.0},    {100.0, 0.0, 0.0},  {100.0, 60.0, 0.0},  {0.0, 60.0, 0.0},
                             {0.0, 0.0, 20.0},   {100.0, 0.0, 20.0}, {100.0, 60.0, 20.0}, {0.0, 60.0, 20.0}};
  for (std::uint32_t k = 0; k < 8; ++k) CAD_CHECK(same_point(b.vertices[k].point, corners[k]));
  // Each face looks the way its role says.
  CAD_CHECK(face_plane(b, 0, Vec3{0.0, 0.0, 1.0}, Point3{50.0, 30.0, 20.0}) && o::stock_face_role(0) == "top");
  CAD_CHECK(face_plane(b, 1, Vec3{0.0, 0.0, -1.0}, Point3{50.0, 30.0, 0.0}) && o::stock_face_role(1) == "bottom");
  CAD_CHECK(face_plane(b, 2, Vec3{0.0, -1.0, 0.0}, Point3{50.0, 0.0, 10.0}) && o::stock_face_role(2) == "side[-Y]");
  CAD_CHECK(face_plane(b, 3, Vec3{1.0, 0.0, 0.0}, Point3{100.0, 30.0, 10.0}) && o::stock_face_role(3) == "side[+X]");
  CAD_CHECK(face_plane(b, 4, Vec3{0.0, 1.0, 0.0}, Point3{50.0, 60.0, 10.0}) && o::stock_face_role(4) == "side[+Y]");
  CAD_CHECK(face_plane(b, 5, Vec3{-1.0, 0.0, 0.0}, Point3{0.0, 30.0, 10.0}) && o::stock_face_role(5) == "side[-X]");
}

CAD_TEST(same_as_make_prism) {
  for (const std::array<double, 3> s : {std::array<double, 3>{100.0, 60.0, 20.0}, std::array<double, 3>{0.1, 3.7, 1e4},
                                        std::array<double, 3>{25.4, 25.4, 25.4}}) {
    const o::StockBuild r = o::make_stock(s, kTol);
    CAD_REQUIRE(r.error == StockError::none);
    const o::PrismBuild p = o::make_prism(
        {Point3{0.0, 0.0, 0.0}, Point3{s[0], 0.0, 0.0}, Point3{s[0], s[1], 0.0}, Point3{0.0, s[1], 0.0}},
        Vec3{0.0, 0.0, s[2]}, kTol);
    CAD_REQUIRE(p.error == o::PrismError::none);
    const cad::topo::Body& a = r.body;
    const cad::topo::Body& b = p.body;
    CAD_REQUIRE(a.vertices.size() == b.vertices.size() && a.edges.size() == b.edges.size() &&
                a.faces.size() == b.faces.size() && a.planes.size() == b.planes.size() &&
                a.lines.size() == b.lines.size() && a.coedges.size() == b.coedges.size() &&
                a.loops.size() == b.loops.size());
    CAD_CHECK(same(a.tol, b.tol) && same(a.tol, kTol));
    for (std::size_t k = 0; k < a.vertices.size(); ++k) CAD_CHECK(same_point(a.vertices[k].point, b.vertices[k].point));
    for (std::size_t k = 0; k < a.planes.size(); ++k) {
      CAD_CHECK(same_point(a.planes[k].origin, b.planes[k].origin) && same_vec(a.planes[k].normal, b.planes[k].normal) &&
                same_vec(a.planes[k].x_dir, b.planes[k].x_dir) && same_vec(a.planes[k].y_dir, b.planes[k].y_dir));
    }
    for (std::size_t k = 0; k < a.edges.size(); ++k) {
      CAD_CHECK(a.edges[k].v0.index == b.edges[k].v0.index && a.edges[k].v1.index == b.edges[k].v1.index &&
                same(a.edges[k].t0, b.edges[k].t0) && same(a.edges[k].t1, b.edges[k].t1));
    }
    const std::optional<double> v = cad::topo::polyhedron_volume(a);
    CAD_REQUIRE(v.has_value());
    CAD_CHECK(std::fabs(*v - s[0] * s[1] * s[2]) < 1e-9 * s[0] * s[1] * s[2]);
    CAD_CHECK(cad::topo::check_topology(a).empty() && cad::topo::check_geometry(a).empty());
  }
}

CAD_TEST(size_errors) {
  CAD_CHECK(fails({0.0, 60.0, 20.0}, kTol, StockError::bad_size, 0));
  CAD_CHECK(fails({100.0, -0.0, 20.0}, kTol, StockError::bad_size, 1));
  CAD_CHECK(fails({100.0, 60.0, -1.0}, kTol, StockError::bad_size, 2));
  CAD_CHECK(fails({kNaN, 60.0, 20.0}, kTol, StockError::bad_size, 0));
  CAD_CHECK(fails({100.0, kInf, 20.0}, kTol, StockError::bad_size, 1));
  CAD_CHECK(fails({100.0, 60.0, -kInf}, kTol, StockError::bad_size, 2));
  // The first bad axis wins, and sizes come before the tolerance.
  CAD_CHECK(fails({100.0, kNaN, -1.0}, kTol, StockError::bad_size, 1));
  CAD_CHECK(fails({100.0, 60.0, 0.0}, kNaN, StockError::bad_size, 2));
}

CAD_TEST(tolerance_and_thin) {
  CAD_CHECK(fails({100.0, 60.0, 20.0}, 0.0, StockError::bad_tolerance, 0));
  CAD_CHECK(fails({100.0, 60.0, 20.0}, -1e-6, StockError::bad_tolerance, 0));
  CAD_CHECK(fails({100.0, 60.0, 20.0}, kNaN, StockError::bad_tolerance, 0));
  CAD_CHECK(fails({100.0, 60.0, 20.0}, kInf, StockError::bad_tolerance, 0));
  // The tolerance comes before too_thin.
  CAD_CHECK(fails({1e-9, 60.0, 20.0}, 0.0, StockError::bad_tolerance, 0));
  // too_thin: a size must be strictly more than 2 * tol.
  CAD_CHECK(fails({2e-6, 60.0, 20.0}, kTol, StockError::too_thin, 0));
  CAD_CHECK(fails({100.0, 1e-6, 20.0}, kTol, StockError::too_thin, 1));
  CAD_CHECK(fails({100.0, 60.0, 1.5e-6}, kTol, StockError::too_thin, 2));
  CAD_CHECK(fails({100.0, 1e-7, 1e-7}, kTol, StockError::too_thin, 1));
  CAD_CHECK(fails({1.0, 1.0, 0.5}, 0.25, StockError::too_thin, 2));
  const o::StockBuild ok = o::make_stock({1.0, 1.0, 0.5000001}, 0.25);
  CAD_CHECK(ok.error == StockError::none && ok.body.faces.size() == 6u);
  const o::StockBuild thin = o::make_stock({100.0, 60.0, 2.1e-6}, kTol);
  CAD_CHECK(thin.error == StockError::none && cad::topo::check_geometry(thin.body).empty());
}

CAD_TEST(roles) {
  const char* roles[6] = {"top", "bottom", "side[-Y]", "side[+X]", "side[+Y]", "side[-X]"};
  for (std::uint32_t f = 0; f < 6; ++f) CAD_CHECK(o::stock_face_role(f) == roles[f]);
  for (std::uint32_t f : {6u, 7u, 100u, 0xFFFFFFFFu}) CAD_CHECK(o::stock_face_role(f).empty());
}
