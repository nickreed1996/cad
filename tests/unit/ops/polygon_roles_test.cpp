// polygon_roles_test.cpp — acceptance tests for T-221: polygon_roles in cad/ops/roles.hpp, the roles
// of a polygon pocket's faces (docs/algorithms/naming.md): "floor" and "wall[<k>]", k the 1-based
// number of the file's edge the wall is under.
//
// - a triangle and a concave hexagon cut with add_recess: one entry per face of the body, "" for the
//   faces the recess did not make, "floor", and wall[1] .. wall[n] in ring order when the ring kept
//   the file's order;
// - reversed: wall k of the recess is the file's edge n - 1 - k, so the numbers run n, n - 1, ..., 1;
// - the numbers are decimal with no padding (wall[10], wall[11], wall[12]);
// - the other role functions are as they were.
#include "cad/ops/roles.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/slot_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/vec2.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using Pts = std::vector<Point2>;

namespace {

struct Cut {
  t::Body body;
  ops::RecessTopology topo;
  bool ok = false;
};

// The ring cut 5 deep into the top face (z = 20, the last face of make_stock's block that faces +Z)
// of a block 100 x 60 x 20.
Cut cut_ring(const g::Ring& ring) {
  Cut c;
  c.body = ops::make_stock({100.0, 60.0, 20.0}, 1e-6).body;
  t::FaceId top{};
  for (std::uint32_t f = 0; f < c.body.faces.size(); ++f) {
    const t::Face& face = c.body.faces[f];
    if (face.surface.kind == t::SurfaceKind::plane && !face.reversed && c.body.planes[face.surface.index].normal.z > 0.5)
      top = t::make_handle<t::FaceTag>(f);
  }
  if (!top.valid()) return c;
  const ops::RecessBuild rb = ops::add_recess(c.body, top, ring, 5.0);
  c.ok = rb.error == ops::RecessError::none;
  c.topo = rb.topo;
  return c;
}

Cut cut(const Pts& p) {
  const g::RingResult r = g::polygon_ring(std::span<const Point2>(p.data(), p.size()));
  return r.error == g::RingError::none ? cut_ring(r.ring) : Cut{};
}

}  // namespace

CAD_TEST(file_order) {
  const Cut c = cut({{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}});
  CAD_REQUIRE(c.ok && c.topo.walls.size() == 3u);
  const std::vector<std::string> r = ops::polygon_roles(c.body, c.topo, false);
  CAD_REQUIRE(r.size() == c.body.faces.size());
  CAD_CHECK(r[c.topo.floor.index] == "floor");
  CAD_CHECK(r[c.topo.walls[0].index] == "wall[1]" && r[c.topo.walls[1].index] == "wall[2]" &&
            r[c.topo.walls[2].index] == "wall[3]");
  // Every other face has no role: 4 roles in all.
  std::size_t named = 0;
  for (const std::string& s : r) named += s.empty() ? 0u : 1u;
  CAD_CHECK(named == 4u);
  for (std::size_t f = 0; f < 6; ++f) CAD_CHECK(r[f].empty());
}

CAD_TEST(reversed_order) {
  const Cut c = cut({{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}});
  CAD_REQUIRE(c.ok && c.topo.walls.size() == 3u);
  const std::vector<std::string> r = ops::polygon_roles(c.body, c.topo, true);
  CAD_REQUIRE(r.size() == c.body.faces.size());
  CAD_CHECK(r[c.topo.floor.index] == "floor");
  CAD_CHECK(r[c.topo.walls[0].index] == "wall[3]" && r[c.topo.walls[1].index] == "wall[2]" &&
            r[c.topo.walls[2].index] == "wall[1]");
  // A concave hexagon both ways.
  const Cut h = cut({{20.0, 10.0}, {40.0, 10.0}, {40.0, 20.0}, {30.0, 21.0}, {31.0, 30.0}, {20.0, 30.0}});
  CAD_REQUIRE(h.ok && h.topo.walls.size() == 6u);
  const std::vector<std::string> kept = ops::polygon_roles(h.body, h.topo, false);
  const std::vector<std::string> rev = ops::polygon_roles(h.body, h.topo, true);
  for (std::size_t k = 0; k < 6; ++k) {
    CAD_CHECK(kept[h.topo.walls[k].index] == "wall[" + std::to_string(k + 1) + "]");
    CAD_CHECK(rev[h.topo.walls[k].index] == "wall[" + std::to_string(6 - k) + "]");
  }
  CAD_CHECK(kept[h.topo.floor.index] == "floor" && rev[h.topo.floor.index] == "floor");
}

CAD_TEST(two_digits) {
  // Twelve corners: a comb with no three corners on a line.
  const Pts p = {{10.0, 10.0}, {90.0, 10.0}, {90.0, 50.0}, {75.0, 51.0}, {74.0, 20.0}, {60.0, 21.0},
                 {59.0, 50.0}, {45.0, 51.0}, {44.0, 20.0}, {30.0, 21.0}, {29.0, 50.0}, {10.0, 51.0}};
  const Cut c = cut(p);
  CAD_REQUIRE(c.ok && c.topo.walls.size() == 12u);
  const std::vector<std::string> r = ops::polygon_roles(c.body, c.topo, false);
  CAD_CHECK(r[c.topo.walls[8].index] == "wall[9]" && r[c.topo.walls[9].index] == "wall[10]" &&
            r[c.topo.walls[11].index] == "wall[12]");
  const std::vector<std::string> v = ops::polygon_roles(c.body, c.topo, true);
  CAD_CHECK(v[c.topo.walls[0].index] == "wall[12]" && v[c.topo.walls[2].index] == "wall[10]" &&
            v[c.topo.walls[11].index] == "wall[1]");
}

CAD_TEST(others_unchanged) {
  const g::RingResult s = g::slot_ring(Point2{50.0, 30.0}, cad::math::Vec2{40.0, 12.0});
  CAD_REQUIRE(s.error == g::RingError::none);
  const Cut c = cut_ring(s.ring);
  CAD_REQUIRE(c.ok && c.topo.walls.size() == 4u);
  const std::vector<std::string> r = ops::slot_roles(c.body, c.topo);
  CAD_CHECK(r[c.topo.floor.index] == "floor" && r[c.topo.walls[0].index] == "wall[-Y]" &&
            r[c.topo.walls[1].index] == "end[+X]");
}
