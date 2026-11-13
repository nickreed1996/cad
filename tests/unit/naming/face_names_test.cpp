// face_names_test.cpp — acceptance tests for T-127: carry_names and face_neighbours in
// cad/naming/face_names.hpp.
//
// - carry_names: the SPEC §0 face mill (stock names in, top_face.floor out), names kept from the old
//   body by index, tool roles by tool face, names copied as they are (duplicates allowed); empty input;
//   errors with the output face: bad which, old face out of range, tool face out of range, a tool face
//   without a role; the first error wins; names empty on error;
// - face_neighbours: a block (each side meets top, bottom and two sides), a hexagonal prism, sorted and
//   without repeats (also when two faces share two edges), dead edges skipped, an edge with both sides on one face (a dangling edge from mev)
//   adds nothing; an empty body.
#include "cad/naming/face_names.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "cad/ops/prism.hpp"
#include "cad/topo/euler.hpp"

namespace n = cad::naming;
using cad::math::Point3;
using cad::math::Vec3;
using n::CarryError;
using n::FaceOrigin;

namespace {

using Adj = std::vector<std::vector<std::uint32_t>>;

const std::vector<std::string> kStock = {"stock.top",      "stock.bottom",   "stock.side[-Y]",
                                         "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]"};

bool fails(const std::vector<FaceOrigin>& o, const std::vector<std::string>& tool, CarryError e, std::uint32_t face) {
  const n::CarryResult r = n::carry_names(kStock, o, tool);
  return r.error == e && r.face == face && r.names.empty();
}

cad::topo::Body block() {
  return cad::ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0},
                               Point3{0.0, 60.0, 0.0}},
                              Vec3{0.0, 0.0, 20.0}, 1e-6)
      .body;
}

}  // namespace

CAD_TEST(carry_face_mill) {
  // The bracket's top_face: the stock's top is gone, the slab's cut face (here tool face 1) is the floor.
  const std::vector<FaceOrigin> o = {{0, 1}, {0, 2}, {1, 1}, {0, 3}, {0, 4}, {0, 5}};
  const std::vector<std::string> tool = {"", "top_face.floor", "", "", "", ""};
  const n::CarryResult r = n::carry_names(kStock, o, tool);
  CAD_REQUIRE(r.error == CarryError::none);
  CAD_CHECK(r.face == 0u);
  CAD_CHECK((r.names == std::vector<std::string>{"stock.bottom", "stock.side[-Y]", "top_face.floor", "stock.side[+X]",
                                                 "stock.side[+Y]", "stock.side[-X]"}));
}

CAD_TEST(carry_general) {
  // Pieces of one old face keep the same name (splits are a later step); a tool face may appear twice.
  const std::vector<FaceOrigin> o = {{1, 3}, {0, 0}, {0, 0}, {1, 3}, {1, 2}, {0, 5}};
  const std::vector<std::string> tool = {"", "slot.floor", "slot.wall[-X]", "slot.wall[+X]"};
  const n::CarryResult r = n::carry_names(kStock, o, tool);
  CAD_REQUIRE(r.error == CarryError::none);
  CAD_CHECK((r.names == std::vector<std::string>{"slot.wall[+X]", "stock.top", "stock.top", "slot.wall[+X]",
                                                 "slot.wall[-X]", "stock.side[-X]"}));
  // Names are copied as they are, whatever they hold.
  const std::vector<std::string> odd = {"a b", "{x}", "\xc3\xa9"};
  const std::vector<FaceOrigin> o2 = {{0, 2}, {0, 0}, {1, 0}};
  const n::CarryResult r2 = n::carry_names(odd, o2, std::vector<std::string>{"t"});
  CAD_REQUIRE(r2.error == CarryError::none);
  CAD_CHECK((r2.names == std::vector<std::string>{"\xc3\xa9", "a b", "t"}));
  // Nothing in, nothing out.
  const n::CarryResult e = n::carry_names(kStock, std::vector<FaceOrigin>{}, std::vector<std::string>{});
  CAD_CHECK(e.error == CarryError::none && e.names.empty() && e.face == 0u);
  const n::CarryResult e2 = n::carry_names(std::vector<std::string>{}, std::vector<FaceOrigin>{{1, 0}},
                                           std::vector<std::string>{"x.y"});
  CAD_CHECK(e2.error == CarryError::none && e2.names.size() == 1u && e2.names[0] == "x.y");
}

CAD_TEST(carry_errors) {
  const std::vector<std::string> tool = {"", "f.floor"};
  CAD_CHECK(fails({{0, 0}, {2, 0}}, tool, CarryError::bad_which, 1));
  CAD_CHECK(fails({{255, 0}}, tool, CarryError::bad_which, 0));
  CAD_CHECK(fails({{0, 5}, {0, 6}}, tool, CarryError::old_face, 1));
  CAD_CHECK(fails({{0, 0xFFFFFFFFu}}, tool, CarryError::old_face, 0));
  CAD_CHECK(fails({{1, 1}, {1, 2}}, tool, CarryError::tool_face, 1));
  CAD_CHECK(fails({{0, 1}, {0, 2}, {1, 0}}, tool, CarryError::no_role, 2));
  CAD_CHECK(fails({{1, 1}}, std::vector<std::string>{}, CarryError::tool_face, 0));
  // The first bad face wins, whatever its error.
  CAD_CHECK(fails({{0, 0}, {1, 0}, {3, 0}, {0, 9}}, tool, CarryError::no_role, 1));
  CAD_CHECK(fails({{0, 0}, {0, 9}, {1, 0}}, tool, CarryError::old_face, 1));
}

CAD_TEST(neighbours_block) {
  const cad::topo::Body b = block();
  const Adj a = n::face_neighbours(b);
  CAD_REQUIRE(a.size() == 6u);
  CAD_CHECK((a[0] == std::vector<std::uint32_t>{2, 3, 4, 5}));
  CAD_CHECK((a[1] == std::vector<std::uint32_t>{2, 3, 4, 5}));
  CAD_CHECK((a[2] == std::vector<std::uint32_t>{0, 1, 3, 5}));
  CAD_CHECK((a[3] == std::vector<std::uint32_t>{0, 1, 2, 4}));
  CAD_CHECK((a[4] == std::vector<std::uint32_t>{0, 1, 3, 5}));
  CAD_CHECK((a[5] == std::vector<std::uint32_t>{0, 1, 2, 4}));
}

CAD_TEST(neighbours_hexagon) {
  std::vector<Point3> base;
  for (int k = 0; k < 6; ++k) {
    const double t = static_cast<double>(k) * (3.141592653589793 / 3.0);
    base.push_back(Point3{10.0 * std::cos(t), 10.0 * std::sin(t), 0.0});
  }
  const cad::ops::PrismBuild p = cad::ops::make_prism(base, Vec3{0.0, 0.0, 5.0}, 1e-6);
  CAD_REQUIRE(p.error == cad::ops::PrismError::none);
  const Adj a = n::face_neighbours(p.body);
  CAD_REQUIRE(a.size() == 8u);
  CAD_CHECK((a[0] == std::vector<std::uint32_t>{2, 3, 4, 5, 6, 7}));
  CAD_CHECK((a[1] == std::vector<std::uint32_t>{2, 3, 4, 5, 6, 7}));
  CAD_CHECK((a[2] == std::vector<std::uint32_t>{0, 1, 3, 7}));
  CAD_CHECK((a[5] == std::vector<std::uint32_t>{0, 1, 4, 6}));
  CAD_CHECK((a[7] == std::vector<std::uint32_t>{0, 1, 2, 6}));
}

CAD_TEST(neighbours_dead_and_dangling) {
  // A dead edge is skipped: in a block each pair of faces shares one edge, so the pair is lost.
  cad::topo::Body d = block();
  const std::uint32_t e0 = 0;
  const cad::topo::Coedge& c = d.coedges[d.edges[e0].coedge.index];
  const std::uint32_t fa = d.loops[c.loop.index].face.index;
  const std::uint32_t fb = d.loops[d.coedges[c.partner.index].loop.index].face.index;
  d.edges[e0].alive = false;
  const Adj a = n::face_neighbours(d);
  CAD_REQUIRE(a.size() == 6u && fa != fb);
  CAD_CHECK(a[fa].size() == 3u && a[fb].size() == 3u);
  for (const std::uint32_t x : a[fa]) CAD_CHECK(x != fb);
  for (const std::uint32_t x : a[fb]) CAD_CHECK(x != fa);
  // A dangling edge hung off the top face's loop has both coedges in the top face: no new neighbour,
  // and the top is never its own neighbour.
  cad::topo::Body g = block();
  const cad::topo::LoopId loop = g.faces[0].first_loop;
  const std::optional<cad::topo::MevResult> m = cad::topo::mev(g, loop, g.loops[loop.index].first, Point3{50.0, 30.0, 20.0});
  CAD_REQUIRE(m.has_value());
  const Adj ga = n::face_neighbours(g);
  CAD_REQUIRE(ga.size() == 6u);
  CAD_CHECK((ga[0] == std::vector<std::uint32_t>{2, 3, 4, 5}));
  // An edge split in two by semv: the two faces now share two edges, and are still listed once.
  cad::topo::Body sp = block();
  const cad::topo::Edge& e = sp.edges[0];
  const Point3 p0 = sp.vertices[e.v0.index].point;
  const Point3 p1 = sp.vertices[e.v1.index].point;
  const Point3 mid{(p0.x + p1.x) * 0.5, (p0.y + p1.y) * 0.5, (p0.z + p1.z) * 0.5};
  CAD_REQUIRE(cad::topo::semv(sp, cad::topo::make_handle<cad::topo::EdgeTag>(0u), mid).has_value());
  CAD_REQUIRE(sp.edges.size() == 13u);
  const Adj sa = n::face_neighbours(sp);
  CAD_REQUIRE(sa.size() == 6u);
  for (std::uint32_t f = 0; f < 6; ++f) CAD_CHECK(sa[f].size() == 4u);
  CAD_CHECK((sa[0] == std::vector<std::uint32_t>{2, 3, 4, 5}));
  // An empty body.
  CAD_CHECK(n::face_neighbours(cad::topo::Body{}).empty());
}
