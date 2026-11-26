// wedge_clear_test.cpp — acceptance tests for T-322: wedge_clear in cad/ops/wedge_clear.hpp (D-027) —
// is the wedge of material a chamfer on a straight edge removes clear of every other face?
//
// The wedge: along the edge, the triangle between the edge and the two lines `size` from it in its
// two faces.
//
// - a block: clear with nothing near; a hole in one of the two faces blocks once the setback
//   reaches it; a pocket wall; a slot's floor, judged by its box because of its arcs;
// - a hole in the end face that runs along the edge, deeper than the chamfer's plane: clear until
//   the plane reaches it;
// - a notched prism: faces before the start and after the end of the edge, and faces outside the
//   planes of the edge's own two faces, are clear;
// - a triangular prism: a slanted plane face is judged by its corners, not by its box;
// - the first face in the way, in index order; the argument errors.
#include "cad/ops/wedge_clear.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::WedgeClearError;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();
const Vec3 kUp{0.0, 0.0, 1.0};

bool near(double a, double b) { return std::fabs(a - b) <= 1e-9; }
bool at_point(Point3 p, Point3 q) { return near(p.x, q.x) && near(p.y, q.y) && near(p.z, q.z); }

// The live edge whose ends are at p and q (either way round); invalid when there is none.
t::EdgeId edge_at(const t::Body& b, Point3 p, Point3 q) {
  for (std::uint32_t i = 0; i < b.edges.size(); ++i) {
    const t::Edge& e = b.edges[i];
    if (!e.alive) continue;
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    if ((at_point(a, p) && at_point(z, q)) || (at_point(a, q) && at_point(z, p))) return t::make_handle<t::EdgeTag>(i);
  }
  return t::EdgeId{};
}

t::Body block() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

bool clear(const t::Body& b, t::EdgeId e, double size) {
  const ops::WedgeClear r = ops::wedge_clear(b, e, size, kTol);
  return r.error == E::none && !r.face.valid();
}
bool blocked_by(const t::Body& b, t::EdgeId e, double size, t::FaceId f) {
  const ops::WedgeClear r = ops::wedge_clear(b, e, size, kTol);
  return r.error == E::blocked && r.face == f;
}
bool is_error(const t::Body& b, t::EdgeId e, double size, double tol, E want) {
  const ops::WedgeClear r = ops::wedge_clear(b, e, size, tol);
  return r.error == want && !r.face.valid();
}

// The four edges of the block along X: each has the top or the bottom as one face and the front or
// the back as the other.
struct LongEdge {
  Point3 p, q;
  double y, z;  // of the edge
};
const LongEdge kLong[4] = {{{0, 0, 20}, {100, 0, 20}, 0, 20},
                           {{0, 60, 20}, {100, 60, 20}, 60, 20},
                           {{0, 0, 0}, {100, 0, 0}, 0, 0},
                           {{0, 60, 0}, {100, 60, 0}, 60, 0}};

}  // namespace

CAD_TEST(a_plain_block) {
  const t::Body b = block();
  for (std::uint32_t i = 0; i < b.edges.size(); ++i) {
    const t::EdgeId e = t::make_handle<t::EdgeTag>(i);
    // The four faces at the edge and its ends are not tested, and the two others are far away.
    CAD_CHECK(clear(b, e, 0.5) && clear(b, e, 5.0) && clear(b, e, 19.0));
  }
  // The opposite faces count once the wedge reaches them: the block is 20 tall and 60 deep, so a
  // setback of 20 on a long edge reaches the face 20 away (the top or the bottom).
  for (const LongEdge& le : kLong) {
    const t::EdgeId e = edge_at(b, le.p, le.q);
    CAD_REQUIRE(e.valid());
    CAD_CHECK(clear(b, e, 20.0 - 2.0 * kTol));
    CAD_CHECK(!clear(b, e, 20.0) && !clear(b, e, 20.0 - 0.5 * kTol) && !clear(b, e, 25.0));
  }
}

CAD_TEST(a_hole_in_one_of_the_two_faces) {
  // A hole of radius 3, 10 deep, in the top at (30, 6): its rim is 3 from the front edge of the top.
  const ops::RecessOpResult h = ops::round_hole(block(), kUp, {30.0, 6.0}, 3.0, 10.0, kTol);
  CAD_REQUIRE(h.error == ops::RecessOpError::none && h.topo.walls.size() == 1u);
  const t::Body& b = h.body;
  const t::EdgeId e = edge_at(b, {0, 0, 20}, {100, 0, 20});
  CAD_REQUIRE(e.valid());
  CAD_CHECK(clear(b, e, 1.0) && clear(b, e, 2.9) && clear(b, e, 3.0 - 2.0 * kTol));
  // Touching is not clear, and the tolerance only widens the wedge.
  CAD_CHECK(blocked_by(b, e, 3.0, h.topo.walls[0]) && blocked_by(b, e, 3.0 - 0.5 * kTol, h.topo.walls[0]));
  CAD_CHECK(blocked_by(b, e, 3.1, h.topo.walls[0]) && blocked_by(b, e, 15.0, h.topo.walls[0]));
  // The other three long edges are far from the hole: from the back edge of the top it is 51 away.
  // From the bottom's front edge its floor is 3 in and 10 up: at 45 degrees the chamfer's plane
  // reaches the floor's box when the setback is 3 + 10, and passes under it until then.
  CAD_CHECK(clear(b, edge_at(b, {0, 60, 20}, {100, 60, 20}), 19.0));
  CAD_CHECK(clear(b, edge_at(b, {0, 0, 0}, {100, 0, 0}), 9.9) && clear(b, edge_at(b, {0, 0, 0}, {100, 0, 0}), 12.9) &&
            blocked_by(b, edge_at(b, {0, 0, 0}, {100, 0, 0}), 13.0, h.topo.walls[0]));
  CAD_CHECK(clear(b, edge_at(b, {0, 60, 0}, {100, 60, 0}), 19.0));
  // A face may be stored reversed (its plane's normal pointing into the material): the answer is the
  // same, because the outward normal is what is used.
  for (int side = 0; side < 2; ++side) {
    t::Body c = b;
    const t::CoedgeId c1 = t::at(c, e).coedge;
    const t::FaceId f = t::at(c, t::at(c, side == 0 ? c1 : t::at(c, c1).partner).loop).face;
    cad::geom::Plane& pl = c.planes[t::at(c, f).surface.index];
    pl.normal = -pl.normal;
    pl.y_dir = -pl.y_dir;
    c.faces[f.index].reversed = !c.faces[f.index].reversed;
    CAD_CHECK(clear(c, e, 2.9) && blocked_by(c, e, 3.0, h.topo.walls[0]) && blocked_by(c, e, 15.0, h.topo.walls[0]));
  }
  // The same hole seen from an upright edge: (0, 0, 0) to (0, 0, 20), between the front and the left
  // side. The hole's box starts at x = 27 and y = 3: the chamfer's plane x + y = size reaches it at 30.
  const t::EdgeId up = edge_at(b, {0, 0, 0}, {0, 0, 20});
  CAD_REQUIRE(up.valid());
  CAD_CHECK(clear(b, up, 26.9) && clear(b, up, 29.9) && blocked_by(b, up, 30.0, h.topo.walls[0]));
}

CAD_TEST(a_pocket_and_a_slot) {
  {  // a pocket 20 x 56, 4 deep, centred in the top: its walls are 2 from the front and back edges
    const ops::RecessOpResult p = ops::rounded_pocket(block(), kUp, {50.0, 30.0}, {20.0, 56.0}, 2.0, 4.0, kTol);
    CAD_REQUIRE(p.error == ops::RecessOpError::none);
    const t::Body& b = p.body;
    for (int i = 0; i < 2; ++i) {
      const t::EdgeId e = edge_at(b, kLong[i].p, kLong[i].q);
      CAD_REQUIRE(e.valid());
      CAD_CHECK(clear(b, e, 1.9) && !clear(b, e, 2.0) && !clear(b, e, 2.1));
    }
    // From the bottom's edges the pocket's floor is 16 up and its walls are 2 in: at 45 degrees the
    // chamfer's plane reaches the floor's near corner when the setback is 2 + 16.
    for (int i = 2; i < 4; ++i) {
      const t::EdgeId e = edge_at(b, kLong[i].p, kLong[i].q);
      CAD_REQUIRE(e.valid());
      CAD_CHECK(clear(b, e, 15.9) && clear(b, e, 17.9) && blocked_by(b, e, 18.0, p.topo.floor) && !clear(b, e, 19.0));
    }
  }
  {  // a slot 4 wide along Y from y = 2 to y = 14, 5 deep: its round end reaches y = 2, though the
     // corners of its floor (where the arcs end) are at y = 4. The floor is judged by its box, which
     // the chamfer's plane reaches at 2 + 5; by its corners it would be 4 + 5. Until then the first
     // face in the way is one of the walls.
    const ops::RecessOpResult s = ops::slot_pocket(block(), kUp, {50.0, 8.0}, {4.0, 12.0}, 5.0, kTol);
    CAD_REQUIRE(s.error == ops::RecessOpError::none);
    const t::Body& b = s.body;
    const t::EdgeId e = edge_at(b, {0, 0, 20}, {100, 0, 20});
    CAD_REQUIRE(e.valid());
    CAD_REQUIRE(s.topo.floor.index < s.topo.walls[0].index);
    CAD_CHECK(clear(b, e, 1.9) && !clear(b, e, 2.0) && !blocked_by(b, e, 2.0, s.topo.floor) &&
              !blocked_by(b, e, 6.9, s.topo.floor));
    CAD_CHECK(blocked_by(b, e, 7.0, s.topo.floor) && blocked_by(b, e, 7.5, s.topo.floor) && blocked_by(b, e, 12.0, s.topo.floor));
  }
}

CAD_TEST(a_hole_along_the_edge_under_the_chamfer) {
  // A hole of radius 1, 30 deep, drilled into the left end (x = 0) at y = 4, z = 16: it runs along
  // the top's front edge, 4 in from the front and 4 down from the top. Its box is 3 to 5 both ways,
  // nearer than a setback of 5 in each face — but the chamfer's plane (y + depth = size) passes above
  // it until the setback is 6.
  const ops::RecessOpResult h = ops::round_hole(block(), Vec3{-1.0, 0.0, 0.0}, {4.0, 16.0}, 1.0, 30.0, kTol);
  CAD_REQUIRE(h.error == ops::RecessOpError::none && h.topo.walls.size() == 1u);
  const t::Body& b = h.body;
  CAD_REQUIRE(near(b.circles[0].frame.origin.y, 4.0) && near(b.circles[0].frame.origin.z, 16.0));
  const t::EdgeId e = edge_at(b, {0, 0, 20}, {100, 0, 20});
  CAD_REQUIRE(e.valid());
  CAD_CHECK(clear(b, e, 2.9) && clear(b, e, 3.5) && clear(b, e, 5.0) && clear(b, e, 5.9));
  CAD_CHECK(blocked_by(b, e, 6.0, h.topo.walls[0]) && blocked_by(b, e, 6.1, h.topo.walls[0]) && blocked_by(b, e, 12.0, h.topo.walls[0]));
  // The left end itself is the edge's end face: it is not tested, the hole's wall is.
  // An upright edge of the left end, (0, 0, 0) to (0, 0, 20): the hole is in one of its two faces,
  // 3 from the edge.
  const t::EdgeId up = edge_at(b, {0, 0, 0}, {0, 0, 20});
  CAD_CHECK(clear(b, up, 2.9) && blocked_by(b, up, 3.0, h.topo.walls[0]));
}

CAD_TEST(a_notched_prism) {
  // 100 x 40 with a notch 20 wide and 5 deep in its front side, swept 50 along Z:
  //
  //      (0,40) ------------------------------ (100,40)
  //        |                                      |
  //        |          (30,5)----(50,5)            |
  //      (0,0) ----- (30,0)      (50,0) ------ (100,0)
  const ops::PrismBuild pb =
      ops::make_prism({{0, 0, 0}, {30, 0, 0}, {30, 5, 0}, {50, 5, 0}, {50, 0, 0}, {100, 0, 0}, {100, 40, 0}, {0, 40, 0}},
                      Vec3{0.0, 0.0, 50.0}, kTol);
  CAD_REQUIRE(pb.error == ops::PrismError::none);
  const t::Body& b = pb.body;
  for (const double z : {0.0, 50.0}) {
    // The front edges left and right of the notch. After the end of the left one (and before the
    // start of the right one) come the notch's far wall and the other front face: both lie in the
    // wedge's cross-section, and only being beyond the edge's end clears them. The notch's floor
    // touches the end at y = 5, so it counts from a setback of 5.
    const t::EdgeId left = edge_at(b, {0, 0, z}, {30, 0, z});
    const t::EdgeId right = edge_at(b, {50, 0, z}, {100, 0, z});
    CAD_REQUIRE(left.valid() && right.valid());
    CAD_CHECK(clear(b, left, 2.0) && clear(b, left, 4.9) && !clear(b, left, 5.0) && !clear(b, left, 8.0));
    CAD_CHECK(clear(b, right, 2.0) && clear(b, right, 4.9) && !clear(b, right, 5.0) && !clear(b, right, 8.0));
    // The edge of the notch's floor. The two front faces are in line with it and nearer than the
    // setback, but they lie outside the plane of the notch's floor. (add_edge_chamfer would refuse
    // this edge for its corners; the wedge is still well defined.)
    const t::EdgeId floor = edge_at(b, {30, 5, z}, {50, 5, z});
    CAD_REQUIRE(floor.valid());
    CAD_CHECK(clear(b, floor, 2.0) && clear(b, floor, 10.0) && clear(b, floor, 34.0) && !clear(b, floor, 35.0));
    // The top (or bottom) edge of the notch's far wall, 5 long: the right front face starts where it
    // ends, outside the wall's plane.
    const t::EdgeId wall = edge_at(b, {50, 5, z}, {50, 0, z});
    CAD_REQUIRE(wall.valid());
    CAD_CHECK(clear(b, wall, 2.0) && clear(b, wall, 19.0));
  }
}

CAD_TEST(a_tab_standing_on_one_of_the_two_faces) {
  // 100 x 40 with two tabs on its back side, each 3 from a corner, swept 50 along Z:
  //
  //         (3,50)---(20,50)        (80,50)---(97,50)
  //           |         |              |         |
  //   (0,40)-(3,40)  (20,40)--------(80,40)  (97,40)-(100,40)
  //     |                                               |
  //   (0,0) ----------------------------------------- (100,0)
  //
  // The upright edges at (0, 40) and (100, 40): one of each edge's two faces is only 3 wide, and the
  // tab's wall stands on its plane there. The wall is not outside that plane (it touches it), so
  // it is in the way as soon as the setback reaches it.
  const ops::PrismBuild pb = ops::make_prism({{0, 0, 0}, {100, 0, 0}, {100, 40, 0}, {97, 40, 0}, {97, 50, 0}, {80, 50, 0},
                                              {80, 40, 0}, {20, 40, 0}, {20, 50, 0}, {3, 50, 0}, {3, 40, 0}, {0, 40, 0}},
                                             Vec3{0.0, 0.0, 50.0}, kTol);
  CAD_REQUIRE(pb.error == ops::PrismError::none);
  const t::Body& b = pb.body;
  for (const double x : {0.0, 100.0}) {
    const t::EdgeId e = edge_at(b, {x, 40, 0}, {x, 40, 50});
    CAD_REQUIRE(e.valid());
    CAD_CHECK(clear(b, e, 1.0) && clear(b, e, 2.9));
    CAD_CHECK(!clear(b, e, 3.0) && !clear(b, e, 3.5) && !clear(b, e, 10.0) && !clear(b, e, 30.0));
  }
  // The upright edges of the front are far from everything.
  CAD_CHECK(clear(b, edge_at(b, {0, 0, 0}, {0, 0, 50}), 30.0) && clear(b, edge_at(b, {100, 0, 0}, {100, 0, 50}), 30.0));
}

CAD_TEST(a_slanted_face_is_judged_by_its_corners) {
  // A right triangle (legs 40 along X and 30 along Y) swept 50 along Z. The slanted face's box is the
  // whole triangle's box, which holds the upright edge at the right angle; its corners do not.
  const ops::PrismBuild pb = ops::make_prism({{0, 0, 0}, {40, 0, 0}, {0, 30, 0}}, Vec3{0.0, 0.0, 50.0}, kTol);
  CAD_REQUIRE(pb.error == ops::PrismError::none);
  const t::Body& b = pb.body;
  const t::EdgeId e = edge_at(b, {0, 0, 0}, {0, 0, 50});
  CAD_REQUIRE(e.valid());
  // The chamfer's plane x + y = size reaches the slanted face's nearest corner (0, 30) at 30.
  CAD_CHECK(clear(b, e, 3.0) && clear(b, e, 29.9) && !clear(b, e, 30.0) && !clear(b, e, 35.0));
  // The upright edge at the sharp corner (40, 0): the face opposite is the left side, x = 0.
  const t::EdgeId sharp = edge_at(b, {40, 0, 0}, {40, 0, 50});
  CAD_REQUIRE(sharp.valid());
  CAD_CHECK(clear(b, sharp, 5.0) && clear(b, sharp, 39.0));
}

CAD_TEST(the_first_face_in_the_way) {
  // Two holes in the top, both 3 from the front edge: the one cut first has the lower face index.
  const ops::RecessOpResult h1 = ops::round_hole(block(), kUp, {70.0, 6.0}, 3.0, 10.0, kTol);
  CAD_REQUIRE(h1.error == ops::RecessOpError::none);
  const ops::RecessOpResult h2 = ops::round_hole(h1.body, kUp, {30.0, 5.0}, 3.0, 10.0, kTol);
  CAD_REQUIRE(h2.error == ops::RecessOpError::none);
  const t::Body& b = h2.body;
  const t::EdgeId e = edge_at(b, {0, 0, 20}, {100, 0, 20});
  CAD_REQUIRE(h1.topo.walls[0].index < h2.topo.walls[0].index);
  CAD_CHECK(clear(b, e, 1.9));
  CAD_CHECK(blocked_by(b, e, 2.5, h2.topo.walls[0]));   // only the second reaches
  CAD_CHECK(blocked_by(b, e, 3.5, h1.topo.walls[0]));   // both do: the first in index order
  // A dead face is not tested: the next in the way is the second hole's wall (the first hole's
  // floor is 10 down, far under the chamfer's plane).
  t::Body c = b;
  c.faces[h1.topo.walls[0].index].alive = false;
  CAD_CHECK(blocked_by(c, e, 3.5, h2.topo.walls[0]));
}

CAD_TEST(what_is_refused) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_edge) == 1 && static_cast<int>(E::bad_size) == 2 &&
            static_cast<int>(E::blocked) == 3);
  const t::Body b = block();
  const t::EdgeId e = edge_at(b, {0, 0, 20}, {100, 0, 20});
  // bad_edge: no such edge; a dead edge; not a straight edge between two different plane faces.
  CAD_CHECK(is_error(b, t::EdgeId{}, 2.0, kTol, E::bad_edge));
  CAD_CHECK(is_error(b, t::make_handle<t::EdgeTag>(12), 2.0, kTol, E::bad_edge));
  {
    t::Body c = b;
    c.edges[e.index].alive = false;
    CAD_CHECK(is_error(c, e, 2.0, kTol, E::bad_edge));
  }
  const t::Body cyl = ops::make_cylinder_solid(cad::geom::Plane{}, 0.0, 0.0, 10.0, 30.0, kTol).body;
  t::EdgeId circle{};
  t::EdgeId seam{};
  for (std::uint32_t i = 0; i < cyl.edges.size(); ++i) {
    if (cyl.edges[i].curve.kind == t::CurveKind::circle) circle = t::make_handle<t::EdgeTag>(i);
    if (cyl.edges[i].curve.kind == t::CurveKind::line) seam = t::make_handle<t::EdgeTag>(i);
  }
  CAD_REQUIRE(circle.valid() && seam.valid());
  CAD_CHECK(is_error(cyl, circle, 2.0, kTol, E::bad_edge));
  CAD_CHECK(is_error(cyl, circle, 0.0, kTol, E::bad_edge));   // before the size
  CAD_CHECK(is_error(cyl, seam, 2.0, kTol, E::bad_edge));     // the cylinder on both sides
  CAD_CHECK(is_error(cyl, seam, 0.0, kTol, E::bad_size));     // the size before the faces
  {  // an arc with two different ends (the round end of a slot's rim): bad_edge, before the size
    const ops::RecessOpResult s = ops::slot_pocket(b, kUp, {50.0, 30.0}, {4.0, 12.0}, 5.0, kTol);
    CAD_REQUIRE(s.error == ops::RecessOpError::none);
    t::EdgeId arc{};
    for (std::uint32_t i = 0; i < s.body.edges.size(); ++i) {
      const t::Edge& ed = s.body.edges[i];
      if (ed.curve.kind == t::CurveKind::circle && !(ed.v0 == ed.v1)) arc = t::make_handle<t::EdgeTag>(i);
    }
    CAD_REQUIRE(arc.valid());
    CAD_CHECK(is_error(s.body, arc, 2.0, kTol, E::bad_edge) && is_error(s.body, arc, 0.0, kTol, E::bad_edge));
  }
  {  // a plane on one side only: a rim's straight neighbour does not exist, so make one — the top of
     // the block given a cylinder for a surface
    t::Body c = b;
    const t::FaceId fa = t::at(c, t::at(c, t::at(c, e).coedge).loop).face;
    c.cylinders.resize(c.planes.size());
    c.faces[fa.index].surface.kind = t::SurfaceKind::cylinder;
    CAD_CHECK(is_error(c, e, 2.0, kTol, E::bad_edge));
    c = b;
    c.cylinders.resize(c.planes.size());
    const t::FaceId fb = t::at(c, t::at(c, t::at(c, t::at(c, e).coedge).partner).loop).face;
    c.faces[fb.index].surface.kind = t::SurfaceKind::cylinder;
    CAD_CHECK(is_error(c, e, 2.0, kTol, E::bad_edge));
  }
  // bad_size: the size or the tolerance not finite and > 0.
  for (const double s : {0.0, -2.0, kNan, kInf, -kInf}) CAD_CHECK(is_error(b, e, s, kTol, E::bad_size));
  for (const double tol : {0.0, -1e-6, kNan, kInf}) CAD_CHECK(is_error(b, e, 2.0, tol, E::bad_size));
  // Any size greater than 0 is taken, the tolerance or less too.
  CAD_CHECK(clear(b, e, kTol) && clear(b, e, 0.25 * kTol));
  {  // an edge no longer than the tolerance
    t::Body c = b;
    const t::Edge& ed = t::at(c, e);
    c.vertices[ed.v1.index].point = c.vertices[ed.v0.index].point + Vec3{0.5 * kTol, 0.0, 0.0};
    CAD_CHECK(is_error(c, e, 2.0, kTol, E::bad_edge));
  }
}
