// extrude_roles_test.cpp — acceptance tests for T-239: the roles of an extruded body's faces
// (cad/ops/extrude_roles.hpp; D-015): `end`, `start`, and the sides — numbered by the file's edges
// for a polygon (`side[1]`, ...), named by the direction they face for a rectangle (`side[-Y]`, ...).
#include "cad/ops/extrude_roles.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"

namespace ops = cad::ops;
using Pts = std::vector<std::array<double, 2>>;
using Names = std::vector<std::string>;

namespace {

ops::ExtrudeResult ex(const Pts& p, std::uint8_t axis) {
  return ops::extrude_polygon(std::span<const std::array<double, 2>>(p.data(), p.size()), axis, 0.0, 10.0, 1e-6);
}

Names poly(const ops::ExtrudeResult& r) {
  return ops::extrude_polygon_roles(std::span<const std::uint32_t>(r.side_edge.data(), r.side_edge.size()));
}

const Pts kRect = {{0.0, 0.0}, {100.0, 0.0}, {100.0, 60.0}, {0.0, 60.0}};
const Pts kRectCw = {{0.0, 0.0}, {0.0, 60.0}, {100.0, 60.0}, {100.0, 0.0}};
const Pts kTri = {{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}};

}  // namespace

CAD_TEST(polygon_sides_by_file_edge) {
  // Anticlockwise on XY: side k is over the file's edge k, counted from 1.
  CAD_CHECK(poly(ex(kTri, 2)) == Names({"end", "start", "side[1]", "side[2]", "side[3]"}));
  // On XZ the base runs backwards: the faces come in another order, each still named by its edge.
  CAD_CHECK(poly(ex(kTri, 1)) == Names({"end", "start", "side[3]", "side[2]", "side[1]"}));
  CAD_CHECK(poly(ex(kRectCw, 2)) == Names({"end", "start", "side[4]", "side[3]", "side[2]", "side[1]"}));
  // Straight from a list of edges; one entry per face, whatever the list holds.
  const std::vector<std::uint32_t> edges = {2u, 0u, 1u, 9u};
  CAD_CHECK(ops::extrude_polygon_roles(std::span<const std::uint32_t>(edges.data(), edges.size())) ==
            Names({"end", "start", "side[3]", "side[1]", "side[2]", "side[10]"}));
  CAD_CHECK(ops::extrude_polygon_roles(std::span<const std::uint32_t>()) == Names({"end", "start"}));
}

CAD_TEST(rect_sides_by_direction) {
  // XY: the sides face -Y, +X, +Y, -X in the order the base runs.
  CAD_CHECK(ops::extrude_rect_roles(ex(kRect, 2).body) ==
            Names({"end", "start", "side[-Y]", "side[+X]", "side[+Y]", "side[-X]"}));
  // Listed the other way round the base is turned back, so the same faces in the same order.
  CAD_CHECK(ops::extrude_rect_roles(ex(kRectCw, 2).body) ==
            Names({"end", "start", "side[-Y]", "side[+X]", "side[+Y]", "side[-X]"}));
  // A rectangle that starts at another corner: the faces come in another order and the names follow
  // the directions.
  CAD_CHECK(ops::extrude_rect_roles(ex({{100.0, 60.0}, {0.0, 60.0}, {0.0, 0.0}, {100.0, 0.0}}, 2).body) ==
            Names({"end", "start", "side[+Y]", "side[-X]", "side[-Y]", "side[+X]"}));
  // XZ: (u, v) = (x, z), so the sides face -Z, +X, +Z, -X; the base is walked backwards there.
  CAD_CHECK(ops::extrude_rect_roles(ex(kRect, 1).body) ==
            Names({"end", "start", "side[-X]", "side[+Z]", "side[+X]", "side[-Z]"}));
  // YZ: (u, v) = (y, z).
  CAD_CHECK(ops::extrude_rect_roles(ex(kRect, 0).body) ==
            Names({"end", "start", "side[-Z]", "side[+Y]", "side[+Z]", "side[-Y]"}));
  // An empty body has no faces and no roles.
  CAD_CHECK(ops::extrude_rect_roles(cad::topo::Body{}).empty());
}
