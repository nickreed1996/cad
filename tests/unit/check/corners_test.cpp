// corners_test.cpp — acceptance tests for T-154: internal_corners in cad/check/corners.hpp
// (docs/algorithms/checks.md, check 1).
//
// - an L-shaped block: its one inside vertical edge is a corner (radius 0, depth the height); its
//   outside edges are not;
// - SPEC §0's bracket (rounded cable_slot): the four corner cylinders, radius 3, depth 8, in face order;
//   the hole bores (full circles) are not corners; nothing else along Z;
// - the same bracket with a square pocket: the four inside wall edges, in edge order;
// - another access direction: only edges along it count (the pocket floor's long edges along X);
// - dead edges are skipped; a convex cylinder (a boss, not reversed) is not a corner;
// - the answer does not depend on which of its two coedges an edge records, nor on whether a planar
//   face is stored with its plane's normal or with the opposite normal and reversed set.
#include "cad/check/corners.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

const double kTol = 1e-6;
const Vec3 kZ{0.0, 0.0, 1.0};

m::PartState build(std::string_view corner) {
  const std::string src = std::string(
                              "part \"b\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                              "  setup top { access +Z }\n"
                              "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                              "  op pocket \"cable_slot\" {\n    setup top\n"
                              "    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n") +
                          std::string(corner) +
                          "  }\n  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n"
                          "    depth 10\n    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  m::BuildResult r = m::build_part(tree, tree.root, kTol);
  return r.error == m::BuildError::none ? std::move(r.state) : m::PartState{};
}

// The names of an edge's two faces, the edge's own coedge's face first.
std::string edge_faces(const m::PartState& s, std::uint32_t e) {
  const t::Edge& edge = s.body.edges[e];
  const t::Coedge& c = s.body.coedges[edge.coedge.index];
  const t::Coedge& p = s.body.coedges[c.partner.index];
  return s.names[s.body.loops[c.loop.index].face.index] + " & " + s.names[s.body.loops[p.loop.index].face.index];
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

}  // namespace

CAD_TEST(l_shape) {
  const cad::ops::PrismBuild p = cad::ops::make_prism(
      {Point3{0.0, 0.0, 0.0}, Point3{40.0, 0.0, 0.0}, Point3{40.0, 10.0, 0.0}, Point3{10.0, 10.0, 0.0},
       Point3{10.0, 30.0, 0.0}, Point3{0.0, 30.0, 0.0}},
      Vec3{0.0, 0.0, 7.0}, kTol);
  CAD_REQUIRE(p.error == cad::ops::PrismError::none);
  const std::vector<ck::Corner> c = ck::internal_corners(p.body, kZ);
  CAD_REQUIRE(c.size() == 1u);
  CAD_CHECK(c[0].edge && near(c[0].radius, 0.0) && near(c[0].depth, 7.0));
  const t::Edge& e = p.body.edges[c[0].index];
  const Point3 a = p.body.vertices[e.v0.index].point;
  CAD_CHECK(near(a.x, 10.0) && near(a.y, 10.0));
  // From -Z the same edge is a corner (the axis, not the sign, matters); from +X there is none.
  CAD_CHECK(ck::internal_corners(p.body, Vec3{0.0, 0.0, -1.0}).size() == 1u);
  CAD_CHECK(ck::internal_corners(p.body, Vec3{1.0, 0.0, 0.0}).empty());
}

CAD_TEST(bracket_rounded) {
  const m::PartState s = build("    corner_radius 3\n");
  CAD_REQUIRE(s.names.size() == 23u);
  const std::vector<ck::Corner> c = ck::internal_corners(s.body, kZ);
  CAD_REQUIRE(c.size() == 4u);
  const char* names[4] = {"cable_slot.corner[+X-Y]", "cable_slot.corner[+X+Y]", "cable_slot.corner[-X+Y]",
                          "cable_slot.corner[-X-Y]"};
  for (std::size_t k = 0; k < 4; ++k) {
    CAD_CHECK(!c[k].edge && s.names[c[k].index] == names[k]);
    CAD_CHECK(near(c[k].radius, 3.0) && near(c[k].depth, 8.0));
  }
  // Along X: the floor's two long edges (between the corner tangent lines: 40 - 2 * 3).
  const std::vector<ck::Corner> x = ck::internal_corners(s.body, Vec3{1.0, 0.0, 0.0});
  CAD_REQUIRE(x.size() == 2u);
  CAD_CHECK(x[0].edge && edge_faces(s, x[0].index) == "cable_slot.floor & cable_slot.wall[-Y]" && near(x[0].depth, 34.0));
  CAD_CHECK(x[1].edge && edge_faces(s, x[1].index) == "cable_slot.floor & cable_slot.wall[+Y]" && near(x[1].depth, 34.0));
}

CAD_TEST(bracket_square) {
  m::PartState s = build("");
  CAD_REQUIRE(s.names.size() == 19u);
  const std::vector<ck::Corner> c = ck::internal_corners(s.body, kZ);
  CAD_REQUIRE(c.size() == 4u);
  const char* pairs[4] = {"cable_slot.wall[-Y] & cable_slot.wall[+X]", "cable_slot.wall[-Y] & cable_slot.wall[-X]",
                          "cable_slot.wall[+X] & cable_slot.wall[+Y]", "cable_slot.wall[+Y] & cable_slot.wall[-X]"};
  for (std::size_t k = 0; k < 4; ++k) {
    CAD_CHECK(c[k].edge && near(c[k].radius, 0.0) && near(c[k].depth, 8.0));
    CAD_CHECK(edge_faces(s, c[k].index) == pairs[k]);
    if (k > 0) CAD_CHECK(c[k - 1].index < c[k].index);
  }
  // A dead edge is not looked at.
  s.body.edges[c[1].index].alive = false;
  const std::vector<ck::Corner> after = ck::internal_corners(s.body, kZ);
  CAD_REQUIRE(after.size() == 3u);
  CAD_CHECK(after[0].index == c[0].index && after[1].index == c[2].index && after[2].index == c[3].index);
}

CAD_TEST(representation) {
  for (const char* corner : {"    corner_radius 3\n", ""}) {
    const m::PartState s = build(corner);
    CAD_REQUIRE(!s.names.empty());
    const std::vector<ck::Corner> want = ck::internal_corners(s.body, kZ);
    CAD_REQUIRE(want.size() == 4u);
    auto same = [&](const std::vector<ck::Corner>& got) {
      if (got.size() != want.size()) return false;
      for (std::size_t k = 0; k < got.size(); ++k)
        if (got[k].edge != want[k].edge || got[k].index != want[k].index || !near(got[k].radius, want[k].radius) ||
            !near(got[k].depth, want[k].depth))
          return false;
      return true;
    };
    // Every edge records its other coedge.
    t::Body swapped = s.body;
    for (t::Edge& e : swapped.edges) e.coedge = swapped.coedges[e.coedge.index].partner;
    CAD_CHECK(same(ck::internal_corners(swapped, kZ)));
    // Every planar face stored the other way round: the same outward normals.
    t::Body flipped = s.body;
    for (t::Face& f : flipped.faces) {
      if (f.surface.kind != t::SurfaceKind::plane) continue;
      flipped.planes[f.surface.index].normal = -flipped.planes[f.surface.index].normal;
      f.reversed = !f.reversed;
    }
    CAD_CHECK(same(ck::internal_corners(flipped, kZ)));
    CAD_CHECK(same(ck::internal_corners(s.body, Vec3{0.0, 0.0, -1.0})));
  }
  // A corner cylinder made convex (not reversed) is no longer a corner.
  m::PartState s = build("    corner_radius 3\n");
  CAD_REQUIRE(!s.names.empty());
  const std::vector<ck::Corner> c = ck::internal_corners(s.body, kZ);
  CAD_REQUIRE(c.size() == 4u);
  s.body.faces[c[0].index].reversed = false;
  const std::vector<ck::Corner> after = ck::internal_corners(s.body, kZ);
  CAD_REQUIRE(after.size() == 3u);
  CAD_CHECK(after[0].index == c[1].index);
}
