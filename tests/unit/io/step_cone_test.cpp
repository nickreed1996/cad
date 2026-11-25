// step_cone_test.cpp — acceptance tests for T-288: the STEP writer writes a cone face (D-022):
// step_cone (cad/io/step_geometry.hpp), step_brep_check (cad/io/step_brep_edges.hpp) and
// step_brep_faces (cad/io/step_brep.hpp).
//
// - step_cone: the placement's four instances, then CONICAL_SURFACE('',#a,radius,semi_angle), the
//   radius and the angle through step_real, the angle in radians as the kernel holds it;
// - step_brep_check takes a body with a cone face; sphere, torus and none are still refused;
// - a frustum writes one CONICAL_SURFACE, after the planes and cylinders, and its wall's
//   ADVANCED_FACE refers to it; a cone no live face uses is not written; a body with a cylinder
//   and a cone writes both, each face on its own surface;
// - a body without cones writes exactly the text it wrote before.
#include "cad/io/step_brep.hpp"
#include "cad/io/step_geometry.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/io/step_brep_edges.hpp"
#include "cad/io/step_file.hpp"
#include "cad/io/step_part.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace io = cad::io;
namespace g = cad::geom;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

constexpr double kTol = 1e-6;
const g::Plane kXY{};

// A frustum on the XY plane: radius r0 at z = 0, r1 at z = h; face 0 the wall (a cone with the
// given half angle), face 1 the start, face 2 the end.
t::Body frustum(double r0, double r1, double h, double half_angle) {
  const Vec3 up = kXY.normal * h;
  const Point3 p0 = g::point_at(kXY, r0, 0.0);
  const Point3 p1 = g::point_at(kXY, r1, 0.0) + up;
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, p0);
  const t::MefResult bottom = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const t::MevResult seam = *t::mev(b, m.loop, bottom.n1, p1);
  const t::MefResult top = *t::mef(b, m.loop, seam.c1, seam.c1);
  const g::Cone cone = r1 > r0 ? g::Cone{g::Plane{kXY.origin, kXY.x_dir, kXY.y_dir, kXY.normal}, r0, half_angle}
                               : g::Cone{g::Plane{kXY.origin + up, kXY.x_dir, -kXY.y_dir, -kXY.normal}, r1, half_angle};
  t::at(b, m.face).surface = t::add_surface(b, cone);
  t::at(b, bottom.face).surface = t::add_surface(b, g::Plane{kXY.origin, kXY.x_dir, -kXY.y_dir, -kXY.normal});
  t::at(b, top.face).surface = t::add_surface(b, g::Plane{kXY.origin + up, kXY.x_dir, kXY.y_dir, kXY.normal});
  t::at(b, bottom.edge).curve = t::add_curve(b, g::Circle{g::Plane{kXY.origin, kXY.x_dir, kXY.y_dir, kXY.normal}, r0});
  t::at(b, bottom.edge).t0 = 0.0;
  t::at(b, bottom.edge).t1 = g::kTwoPi;
  t::at(b, seam.edge).curve = t::add_curve(b, *g::line_through(p0, p1, 0.0));
  t::at(b, seam.edge).t0 = 0.0;
  t::at(b, seam.edge).t1 = cad::math::length(p1 - p0);
  t::at(b, top.edge).curve = t::add_curve(b, g::Circle{g::Plane{kXY.origin + up, kXY.x_dir, -kXY.y_dir, -kXY.normal}, r1});
  t::at(b, top.edge).t0 = 0.0;
  t::at(b, top.edge).t1 = g::kTwoPi;
  return b;
}

std::size_t count(const std::string& text, const std::string& what) {
  std::size_t n = 0;
  for (std::size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) ++n;
  return n;
}

// The instance number N of the first line "#N=<head>..." in the file, 0 when there is none.
int number_of(const io::StepFile& f, const std::string& head) {
  for (std::size_t i = 0; i < f.instances.size(); ++i)
    if (f.instances[i].rfind(head, 0) == 0) return static_cast<int>(i) + 1;
  return 0;
}

const std::vector<std::string> kNames = {"wall", "start", "end"};

}  // namespace

CAD_TEST(the_cone_instance) {
  io::StepFile f;
  io::step_point(f, Point3{9.0, 9.0, 9.0});   // something already in the file: numbers start at 2
  g::Cone c;
  c.frame = g::Plane{Point3{10.0, 0.0, -5.0}, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, -1.0, 0.0}, Vec3{0.0, 0.0, -1.0}};
  c.radius = 3.175;
  c.half_angle = 0.5;
  CAD_CHECK(io::step_cone(f, c) == 6);
  CAD_REQUIRE(f.instances.size() == 6u);
  CAD_CHECK(f.instances[1] == "CARTESIAN_POINT('',(10.,0.,-5.))");
  CAD_CHECK(f.instances[2] == "DIRECTION('',(0.,0.,-1.))");
  CAD_CHECK(f.instances[3] == "DIRECTION('',(1.,0.,0.))");
  CAD_CHECK(f.instances[4] == "AXIS2_PLACEMENT_3D('',#2,#3,#4)");
  CAD_CHECK(f.instances[5] == "CONICAL_SURFACE('',#5,3.175,0.5)");
  // A radius of 0 (the apex at the frame's origin) is written as it is.
  c.radius = 0.0;
  c.half_angle = 0.25;
  CAD_CHECK(io::step_cone(f, c) == 11 && f.instances[10] == "CONICAL_SURFACE('',#10,0.,0.25)");
}

CAD_TEST(the_check_takes_a_cone) {
  t::Body b = frustum(10.0, 4.0, 12.0, 0.5);
  CAD_CHECK(io::step_brep_check(b).error == io::StepBrepError::none);
  for (const t::SurfaceKind k : {t::SurfaceKind::sphere, t::SurfaceKind::torus, t::SurfaceKind::none}) {
    t::Body x = b;
    x.faces[2].surface.kind = k;
    const io::StepBrepCheck c = io::step_brep_check(x);
    CAD_CHECK(c.error == io::StepBrepError::surface && c.index == 2u);
  }
}

CAD_TEST(a_frustum) {
  const t::Body b = frustum(10.0, 4.0, 12.0, 0.5);
  io::StepFile f;
  const io::StepBrep r = io::step_brep(f, b, kNames, "cone");
  CAD_REQUIRE(r.check.error == io::StepBrepError::none && r.solid > 0);
  const int cone = number_of(f, "CONICAL_SURFACE(");
  CAD_REQUIRE(cone > 0);
  // The narrowing wall's frame is at its top, radius 4, and the angle is the cone's own.
  CAD_CHECK(f.instances[static_cast<std::size_t>(cone) - 1].find(",4.,0.5)") != std::string::npos);
  std::size_t cones = 0, planes = 0, last_plane = 0;
  for (std::size_t i = 0; i < f.instances.size(); ++i) {
    if (f.instances[i].rfind("CONICAL_SURFACE(", 0) == 0) ++cones;
    if (f.instances[i].rfind("PLANE(", 0) == 0) {
      ++planes;
      last_plane = i + 1;
    }
  }
  CAD_CHECK(cones == 1u && planes == 2u && static_cast<int>(last_plane) < cone);   // surfaces: planes, then the cone
  // The wall's face is on the cone, the two ends on planes; nothing is reversed.
  std::size_t faces = 0;
  for (const std::string& s : f.instances) {
    if (s.rfind("ADVANCED_FACE(", 0) != 0) continue;
    ++faces;
    const std::string ref = ",#" + std::to_string(cone) + ",.T.)";
    const bool on_cone = s.size() >= ref.size() && s.compare(s.size() - ref.size(), ref.size(), ref) == 0;
    CAD_CHECK(on_cone == (s.rfind("ADVANCED_FACE('wall'", 0) == 0));
  }
  CAD_CHECK(faces == 3u);
  // The whole file: one cone, no cylinder.
  const io::StepPart p = io::step_part_text(b, kNames, "cone", "test");
  CAD_REQUIRE(p.check.error == io::StepBrepError::none);
  CAD_CHECK(count(p.text, "CONICAL_SURFACE(") == 1u && count(p.text, "CYLINDRICAL_SURFACE(") == 0u &&
            count(p.text, "ADVANCED_FACE(") == 3u);
}

CAD_TEST(cones_beside_cylinders_and_unused_cones) {
  {  // a cone no live face uses is not written
    t::Body b = frustum(4.0, 10.0, 12.0, 0.5);
    (void)t::add_surface(b, g::Cone{kXY, 1.0, 0.25});
    io::StepFile f;
    CAD_REQUIRE(io::step_brep(f, b, kNames, "cone").check.error == io::StepBrepError::none);
    std::size_t cones = 0;
    for (const std::string& s : f.instances) cones += s.rfind("CONICAL_SURFACE(", 0) == 0 ? 1u : 0u;
    CAD_CHECK(cones == 1u);
    // The widening wall's frame is at its bottom: radius 4.
    CAD_CHECK(f.instances[static_cast<std::size_t>(number_of(f, "CONICAL_SURFACE(")) - 1].find(",4.,0.5)") != std::string::npos);
  }
  {  // a body with a cylinder face and a cone face: both surfaces, cylinders first, each face on its own
    t::Body b = frustum(10.0, 4.0, 12.0, 0.5);
    const t::SurfaceRef cyl = t::add_surface(b, g::Cylinder{kXY, 7.0});
    b.faces[1].surface = cyl;   // not a sensible solid; the writer is not asked to judge that
    io::StepFile f;
    CAD_REQUIRE(io::step_brep(f, b, kNames, "mixed").check.error == io::StepBrepError::none);
    const int cy = number_of(f, "CYLINDRICAL_SURFACE(");
    const int co = number_of(f, "CONICAL_SURFACE(");
    CAD_REQUIRE(cy > 0 && co > 0);
    CAD_CHECK(cy < co);
    for (const std::string& s : f.instances) {
      if (s.rfind("ADVANCED_FACE('wall'", 0) == 0) CAD_CHECK(s.find(",#" + std::to_string(co) + ",") != std::string::npos);
      if (s.rfind("ADVANCED_FACE('start'", 0) == 0) CAD_CHECK(s.find(",#" + std::to_string(cy) + ",") != std::string::npos);
    }
  }
  {  // a body without cones writes no cone
    const cad::ops::CylinderSolidBuild c = cad::ops::make_cylinder_solid(kXY, 0, 0, 5.0, 10.0, kTol);
    CAD_REQUIRE(c.error == cad::ops::CylinderSolidError::none);
    const io::StepPart p = io::step_part_text(c.body, kNames, "post", "test");
    CAD_REQUIRE(p.check.error == io::StepBrepError::none);
    CAD_CHECK(count(p.text, "CONICAL_SURFACE(") == 0u && count(p.text, "CYLINDRICAL_SURFACE(") == 1u);
  }
}
