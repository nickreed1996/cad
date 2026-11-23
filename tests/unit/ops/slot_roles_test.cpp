// slot_roles_test.cpp — acceptance tests for T-213: slot_roles in cad/ops/roles.hpp, the roles of a
// slot pocket's faces (docs/algorithms/naming.md): floor, wall[<side>] for the two straight sides and
// end[<side>] for the two half-cylinder ends.
//
// - a slot in each of the six faces of a block, long in the face's x direction and long in its y
//   direction: the five roles, each on the face it describes (a wall's side is where the wall is
//   seen from the slot's centre, an end's side where the end is), every other face "";
// - the roles do not depend on the ring's edge order or on the face's frame;
// - recess_roles is as it was.
#include "cad/ops/roles.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/slot_ring.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using Names = std::vector<std::string>;

namespace {

const double kTol = 1e-6;

double comp(Vec3 v, std::size_t k) { return k == 0 ? v.x : (k == 1 ? v.y : v.z); }

// The axis (0, 1, 2) an exact axis direction runs along, and its letter.
std::size_t axis_of(Vec3 d) {
  std::size_t k = 0;
  for (std::size_t i = 1; i < 3; ++i)
    if (std::fabs(comp(d, i)) > std::fabs(comp(d, k))) k = i;
  return k;
}

std::string side(bool plus, std::size_t axis) { return std::string(plus ? "+" : "-") + "XYZ"[axis]; }

Names sorted_nonempty(const Names& r) {
  Names out;
  for (const std::string& s : r)
    if (!s.empty()) out.push_back(s);
  std::sort(out.begin(), out.end());
  return out;
}

struct Cut {
  t::Body body;
  ops::RecessTopology topo;
  Point3 center{};
  std::size_t long_axis = 0;   // the part axis the slot is long in
  std::size_t short_axis = 0;  // the part axis across it
  std::size_t old_faces = 0;
  bool ok = false;
};

// A slot 14 by 6 (or 6 by 14 when long_y) in the frame of face f of the 100 x 60 x 20 block, centred
// on the face's middle, 3 deep.
Cut cut(std::uint32_t f, bool long_y) {
  Cut out;
  out.body = ops::make_stock({100.0, 60.0, 20.0}, kTol).body;
  out.old_faces = out.body.faces.size();
  const t::FaceId face = t::make_handle<t::FaceTag>(f);
  const g::Plane plane = out.body.planes[out.body.faces[f].surface.index];
  // The middle of the face: the block's centre moved onto the plane.
  const Point3 mid{50.0, 30.0, 10.0};
  const double off = cad::math::dot(mid - plane.origin, plane.normal);
  out.center = mid - off * plane.normal;
  const std::array<double, 2> c = g::project(plane, out.center);
  const g::RingResult r = g::slot_ring(g::Point2{c[0], c[1]}, long_y ? g::Vec2{6.0, 14.0} : g::Vec2{14.0, 6.0});
  if (r.error != g::RingError::none) return out;
  if (ops::check_recess(out.body, face, r.ring, 3.0, kTol).error != ops::PlacementError::none) return out;
  const ops::RecessBuild rb = ops::add_recess(out.body, face, r.ring, 3.0);
  if (rb.error != ops::RecessError::none) return out;
  out.topo = rb.topo;
  out.long_axis = axis_of(long_y ? plane.y_dir : plane.x_dir);
  out.short_axis = axis_of(long_y ? plane.x_dir : plane.y_dir);
  out.ok = t::check_topology(out.body).empty();
  return out;
}

}  // namespace

CAD_TEST(every_face_both_directions) {
  for (std::uint32_t f = 0; f < 6; ++f) {
    for (const bool long_y : {false, true}) {
      const Cut c = cut(f, long_y);
      CAD_REQUIRE(c.ok && c.topo.walls.size() == 4u);
      const Names r = ops::slot_roles(c.body, c.topo);
      CAD_REQUIRE(r.size() == c.body.faces.size());
      const std::string end_plus = "end[" + side(true, c.long_axis) + "]";
      const std::string end_minus = "end[" + side(false, c.long_axis) + "]";
      const std::string wall_plus = "wall[" + side(true, c.short_axis) + "]";
      const std::string wall_minus = "wall[" + side(false, c.short_axis) + "]";
      Names want = {end_plus, end_minus, "floor", wall_plus, wall_minus};
      std::sort(want.begin(), want.end());
      CAD_CHECK(sorted_nonempty(r) == want);
      // The old faces have no role; the floor is the floor.
      for (std::size_t k = 0; k < c.old_faces; ++k) CAD_CHECK(r[k].empty());
      CAD_CHECK(r[c.topo.floor.index] == "floor");
      // Each wall's role says where it is, seen from the slot's centre.
      for (const t::FaceId w : c.topo.walls) {
        const t::Face& face = t::at(c.body, w);
        const std::string& role = r[w.index];
        if (face.surface.kind == t::SurfaceKind::plane) {
          const double d = comp(c.body.planes[face.surface.index].origin - c.center, c.short_axis);
          CAD_CHECK(std::fabs(d) > 2.9 && std::fabs(d) < 3.1);
          CAD_CHECK(role == (d > 0.0 ? wall_plus : wall_minus));
        } else {
          CAD_REQUIRE(face.surface.kind == t::SurfaceKind::cylinder);
          const double d = comp(c.body.cylinders[face.surface.index].frame.origin - c.center, c.long_axis);
          CAD_CHECK(std::fabs(d) > 3.9 && std::fabs(d) < 4.1);
          CAD_CHECK(role == (d > 0.0 ? end_plus : end_minus));
        }
      }
    }
  }
}

CAD_TEST(top_face_names) {
  // The top (+Z) of the block, whatever its index: a slot long in x has ends ±X and walls ±Y.
  for (std::uint32_t f = 0; f < 6; ++f) {
    const t::Body b = ops::make_stock({100.0, 60.0, 20.0}, kTol).body;
    const g::Plane& plane = b.planes[b.faces[f].surface.index];
    if (!(plane.normal.z > 0.5)) continue;
    const bool x_along_x = std::fabs(plane.x_dir.x) > 0.5;
    const Cut c = cut(f, !x_along_x);
    CAD_REQUIRE(c.ok);
    CAD_CHECK(sorted_nonempty(ops::slot_roles(c.body, c.topo)) ==
              (Names{"end[+X]", "end[-X]", "floor", "wall[+Y]", "wall[-Y]"}));
    const Cut d = cut(f, x_along_x);
    CAD_REQUIRE(d.ok);
    CAD_CHECK(sorted_nonempty(ops::slot_roles(d.body, d.topo)) ==
              (Names{"end[+Y]", "end[-Y]", "floor", "wall[+X]", "wall[-X]"}));
  }
}

CAD_TEST(recess_roles_unchanged) {
  const t::Body b = ops::make_stock({100.0, 60.0, 20.0}, kTol).body;
  const ops::RecessOpResult p = ops::rounded_pocket(b, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
  CAD_REQUIRE(p.error == ops::RecessOpError::none);
  CAD_CHECK(sorted_nonempty(ops::recess_roles(p.body, p.topo, 2, false)) ==
            (Names{"corner[+X+Y]", "corner[+X-Y]", "corner[-X+Y]", "corner[-X-Y]", "floor", "wall[+X]", "wall[+Y]",
                   "wall[-X]", "wall[-Y]"}));
  const ops::RecessOpResult h = ops::round_hole(b, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 2.0, 3.0, kTol);
  CAD_REQUIRE(h.error == ops::RecessOpError::none);
  CAD_CHECK(sorted_nonempty(ops::recess_roles(h.body, h.topo, 2, true)) == (Names{"bore", "floor"}));
}
