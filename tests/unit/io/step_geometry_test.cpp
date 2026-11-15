// step_geometry_test.cpp — acceptance tests for T-166: step_triple, step_point, step_direction,
// step_placement, step_plane, step_cylinder, step_line and step_circle in cad/io/step_geometry.hpp,
// the STEP instances of the kernel's points, frames, surfaces and curves (docs/algorithms/step.md,
// "The entity subset").
//
// - step_triple: three reals through step_real, comma-separated, in parentheses;
// - step_point / step_direction: one instance each, the number returned, no normalization;
// - step_placement: origin, normal, x_dir, then the placement referring to them, numbered after the
//   instances already in the file; y_dir is not written;
// - step_plane / step_cylinder / step_circle: the placement's four instances then the surface or
//   curve, the radius through step_real;
// - step_line: point, direction, VECTOR with magnitude 1., LINE;
// - two calls in a row: each one's references point to its own instances.
#include "cad/io/step_geometry.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>

namespace io = cad::io;
namespace geom = cad::geom;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

geom::Plane frame(Point3 origin, Vec3 normal, Vec3 x_dir) {
  geom::Plane p;
  p.origin = origin;
  p.normal = normal;
  p.x_dir = x_dir;
  p.y_dir = Vec3{7.0, 7.0, 7.0};  // never written: a wrong value would show up in the text
  return p;
}

}  // namespace

CAD_TEST(triple) {
  CAD_CHECK(io::step_triple(0.0, 1.5, -2.0) == "(0.,1.5,-2.)");
  CAD_CHECK(io::step_triple(-0.0, 6.35, 1e-6) == "(0.,6.35,1.E-06)");
  CAD_CHECK(io::step_triple(0.1, 0.2, 0.30000000000000004) == "(0.1,0.2,0.30000000000000004)");
}

CAD_TEST(point_and_direction) {
  io::StepFile f;
  CAD_CHECK(io::step_point(f, Point3{1.0, 2.0, 3.0}) == 1);
  CAD_CHECK(io::step_direction(f, Vec3{0.0, 0.0, 1.0}) == 2);
  CAD_CHECK(io::step_direction(f, Vec3{0.6, 0.8, 0.0}) == 3);
  CAD_CHECK(io::step_direction(f, Vec3{0.0, 0.0, 2.0}) == 4);  // written as given
  CAD_CHECK(f.instances.size() == 4);
  CAD_CHECK(f.instances[0] == "CARTESIAN_POINT('',(1.,2.,3.))");
  CAD_CHECK(f.instances[1] == "DIRECTION('',(0.,0.,1.))");
  CAD_CHECK(f.instances[2] == "DIRECTION('',(0.6,0.8,0.))");
  CAD_CHECK(f.instances[3] == "DIRECTION('',(0.,0.,2.))");
}

CAD_TEST(placement) {
  io::StepFile f;
  io::step_add(f, "DUMMY()");
  const int a = io::step_placement(f, frame(Point3{1.0, 2.0, 3.0}, Vec3{0.0, 0.0, -1.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(a == 5);
  CAD_CHECK(f.instances.size() == 5);
  CAD_CHECK(f.instances[1] == "CARTESIAN_POINT('',(1.,2.,3.))");
  CAD_CHECK(f.instances[2] == "DIRECTION('',(0.,0.,-1.))");
  CAD_CHECK(f.instances[3] == "DIRECTION('',(0.,1.,0.))");
  CAD_CHECK(f.instances[4] == "AXIS2_PLACEMENT_3D('',#2,#3,#4)");
}

CAD_TEST(plane) {
  io::StepFile f;
  const int s = io::step_plane(f, frame(Point3{0.0, 0.0, 20.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}));
  CAD_CHECK(s == 5);
  CAD_CHECK(f.instances.size() == 5);
  CAD_CHECK(f.instances[0] == "CARTESIAN_POINT('',(0.,0.,20.))");
  CAD_CHECK(f.instances[1] == "DIRECTION('',(0.,0.,1.))");
  CAD_CHECK(f.instances[2] == "DIRECTION('',(1.,0.,0.))");
  CAD_CHECK(f.instances[3] == "AXIS2_PLACEMENT_3D('',#1,#2,#3)");
  CAD_CHECK(f.instances[4] == "PLANE('',#4)");
}

CAD_TEST(cylinder) {
  io::StepFile f;
  io::step_add(f, "DUMMY()");
  io::step_add(f, "DUMMY()");
  geom::Cylinder c;
  c.frame = frame(Point3{10.0, 0.0, -5.0}, Vec3{0.0, 0.0, -1.0}, Vec3{1.0, 0.0, 0.0});
  c.radius = 3.175;
  CAD_CHECK(io::step_cylinder(f, c) == 7);
  CAD_CHECK(f.instances.size() == 7);
  CAD_CHECK(f.instances[2] == "CARTESIAN_POINT('',(10.,0.,-5.))");
  CAD_CHECK(f.instances[3] == "DIRECTION('',(0.,0.,-1.))");
  CAD_CHECK(f.instances[4] == "DIRECTION('',(1.,0.,0.))");
  CAD_CHECK(f.instances[5] == "AXIS2_PLACEMENT_3D('',#3,#4,#5)");
  CAD_CHECK(f.instances[6] == "CYLINDRICAL_SURFACE('',#6,3.175)");
}

CAD_TEST(line) {
  io::StepFile f;
  geom::Line l;
  l.origin = Point3{0.0, 0.0, 5.0};
  l.dir = Vec3{0.0, 1.0, 0.0};
  CAD_CHECK(io::step_line(f, l) == 4);
  CAD_CHECK(f.instances.size() == 4);
  CAD_CHECK(f.instances[0] == "CARTESIAN_POINT('',(0.,0.,5.))");
  CAD_CHECK(f.instances[1] == "DIRECTION('',(0.,1.,0.))");
  CAD_CHECK(f.instances[2] == "VECTOR('',#2,1.)");
  CAD_CHECK(f.instances[3] == "LINE('',#1,#3)");
}

CAD_TEST(circle) {
  io::StepFile f;
  io::step_add(f, "DUMMY()");
  geom::Circle c;
  c.frame = frame(Point3{25.0, 12.5, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0});
  c.radius = 2.5;
  CAD_CHECK(io::step_circle(f, c) == 6);
  CAD_CHECK(f.instances.size() == 6);
  CAD_CHECK(f.instances[1] == "CARTESIAN_POINT('',(25.,12.5,0.))");
  CAD_CHECK(f.instances[4] == "AXIS2_PLACEMENT_3D('',#2,#3,#4)");
  CAD_CHECK(f.instances[5] == "CIRCLE('',#5,2.5)");
}

CAD_TEST(calls_in_a_row) {
  io::StepFile f;
  geom::Line l;
  CAD_CHECK(io::step_line(f, l) == 4);  // the default line: the X axis
  CAD_CHECK(f.instances[1] == "DIRECTION('',(1.,0.,0.))");
  CAD_CHECK(io::step_plane(f, geom::Plane{}) == 9);
  CAD_CHECK(f.instances[7] == "AXIS2_PLACEMENT_3D('',#5,#6,#7)");
  CAD_CHECK(f.instances[8] == "PLANE('',#8)");
  CAD_CHECK(io::step_line(f, l) == 13);
  CAD_CHECK(f.instances[11] == "VECTOR('',#11,1.)");
  CAD_CHECK(f.instances[12] == "LINE('',#10,#12)");
  const std::string text = io::step_file_text(f, "p", "0.1.0");
  CAD_CHECK(text.find("#9=PLANE('',#8);\n#10=CARTESIAN_POINT('',(0.,0.,0.));\n") != std::string::npos);
}
