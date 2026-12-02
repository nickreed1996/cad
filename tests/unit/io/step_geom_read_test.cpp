// step_geom_read_test.cpp — acceptance tests for T-443: step_read_point, step_read_direction,
// step_read_placement, step_read_curve and step_read_surface in cad/io/step_geom_read.hpp (D-066
// point 12).
//
// - our own file: every LINE and PLANE of a stock block's export reads back to the body's own;
// - a hand file with every entity: lengths scaled (mm, inch), directions not scaled, placement defaults
//   for $, a ref_direction not perpendicular to the axis, a VECTOR's magnitude ignored, an ellipse
//   written with its longer axis second, SURFACE_CURVE and SEAM_CURVE read as their 3D curve, a cone's
//   angle in degrees, integer coordinates;
// - every error with its instance and entity: wrong_entity, bad_param, degenerate (each make_* refusal
//   and the tolerance it uses), unsupported, and an error deep in a reference chain naming the deepest
//   instance.
#include "cad/io/step_geom_read.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_parse.hpp"
#include "cad/io/step_part.hpp"
#include "cad/io/step_units.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
using E = io::StepGeomError;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

bool eq(double a, double b) { return !(a < b) && !(a > b); }
bool eq(Point3 a, Point3 b) { return eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z); }
bool eq(Vec3 a, Vec3 b) { return eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z); }
bool near(double a, double b) { return std::fabs(a - b) <= 1e-12; }
bool near(Vec3 a, Vec3 b) { return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z); }

struct Parsed {
  std::string text;
  io::StepData d;
};

void parse(Parsed& p, std::string_view data) {
  p.text = "ISO-10303-21;\nHEADER;\nFILE_NAME('x');\nENDSEC;\nDATA;\n" + std::string(data) +
           "ENDSEC;\nEND-ISO-10303-21;\n";
  p.d = io::parse_step(p.text);
  CAD_CHECK(p.d.error == io::StepParseError::none);
}

io::StepUnits mm() { return io::StepUnits{}; }

io::StepUnits inch() {
  io::StepUnits u;
  u.mm = 25.4;
  u.uncertainty = 1e-6 * 25.4;
  return u;
}

bool status_is(const io::StepGeomStatus& s, E e, std::uint64_t instance, std::string_view entity) {
  return s.error == e && s.instance == instance && s.entity == entity;
}

const std::string kGeometry =
    "#1=CARTESIAN_POINT('',(1.5,-2.,3.));\n"
    "#2=DIRECTION('',(0.,0.,2.));\n"
    "#3=DIRECTION('',(1.,0.,1.));\n"
    "#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n"
    "#5=AXIS2_PLACEMENT_3D('',#1,$,$);\n"
    "#6=VECTOR('',#3,5.);\n"
    "#7=LINE('',#1,#6);\n"
    "#8=CIRCLE('',#4,2.5);\n"
    "#9=ELLIPSE('',#5,4.,1.);\n"
    "#10=ELLIPSE('',#5,1.,4.);\n"
    "#11=SURFACE_CURVE('',#8,(#40),.CURVE_3D.);\n"
    "#12=SEAM_CURVE('',#7,(#40,#40),.PCURVE_S1.);\n"
    "#13=PLANE('',#4);\n"
    "#14=CYLINDRICAL_SURFACE('',#5,3);\n"
    "#15=CONICAL_SURFACE('',#4,2.,30.);\n"
    "#16=SPHERICAL_SURFACE('',#5,7.5);\n"
    "#17=TOROIDAL_SURFACE('',#4,10.,2.);\n"
    "#18=CONICAL_SURFACE('',#4,0.,0.5);\n"
    "#40=PCURVE('',#13,#41);\n"
    "#41=DEFINITIONAL_REPRESENTATION('',(#7),#42);\n"
    "#42=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('',''));\n";

}  // namespace

CAD_TEST(our_own_file) {
  const cad::ops::StockBuild s = cad::ops::make_stock({40.0, 30.0, 20.0}, 1e-6);
  CAD_REQUIRE(s.error == cad::ops::StockError::none);
  std::vector<std::string> names(s.body.faces.size(), "f");
  const io::StepPart p = io::step_part_text(s.body, names, "block", "0.1.0");
  const io::StepData d = io::parse_step(p.text);
  CAD_REQUIRE(d.error == io::StepParseError::none);
  std::size_t lines = 0, planes = 0;
  for (const io::StepInstance& in : d.instances) {
    const std::string_view n = d.records[in.first_record].name;
    if (in.record_count == 1 && n == "LINE") {
      const io::StepCurve c = io::step_read_curve(d, mm(), in.id);
      CAD_REQUIRE(c.status.error == E::none && c.kind == cad::topo::CurveKind::line);
      CAD_CHECK(eq(c.line.origin, s.body.lines[lines].origin) && eq(c.line.dir, s.body.lines[lines].dir));
      ++lines;
    }
    if (in.record_count == 1 && n == "PLANE") {
      const io::StepSurface f = io::step_read_surface(d, mm(), in.id);
      CAD_REQUIRE(f.status.error == E::none && f.kind == cad::topo::SurfaceKind::plane);
      const cad::geom::Plane& want = s.body.planes[planes];
      CAD_CHECK(eq(f.plane.origin, want.origin) && eq(f.plane.normal, want.normal) &&
                eq(f.plane.x_dir, want.x_dir) && eq(f.plane.y_dir, want.y_dir));
      ++planes;
    }
  }
  CAD_CHECK(lines == s.body.lines.size() && lines == 12u);
  CAD_CHECK(planes == s.body.planes.size() && planes == 6u);
}

CAD_TEST(every_entity) {
  Parsed p;
  parse(p, kGeometry);
  const io::StepData& d = p.d;
  // Points scale; directions do not.
  const io::StepPoint pt = io::step_read_point(d, inch(), 1);
  CAD_CHECK(pt.status.error == E::none && eq(pt.point, Point3{1.5 * 25.4, -2. * 25.4, 3. * 25.4}));
  const io::StepDirection dir = io::step_read_direction(d, 2);
  CAD_CHECK(dir.status.error == E::none && eq(dir.dir, Vec3{0., 0., 2.}));
  // A placement: the axis normalized, the ref_direction made perpendicular (make_plane).
  const io::StepPlacement pl = io::step_read_placement(d, mm(), 4);
  CAD_REQUIRE(pl.status.error == E::none);
  CAD_CHECK(eq(pl.frame.origin, Point3{1.5, -2., 3.}));
  CAD_CHECK(eq(pl.frame.normal, Vec3{0., 0., 1.}) && eq(pl.frame.x_dir, Vec3{1., 0., 0.}) &&
            eq(pl.frame.y_dir, Vec3{0., 1., 0.}));
  const io::StepPlacement pd = io::step_read_placement(d, inch(), 5);
  CAD_REQUIRE(pd.status.error == E::none);
  CAD_CHECK(eq(pd.frame.origin, Point3{1.5 * 25.4, -2. * 25.4, 3. * 25.4}));
  CAD_CHECK(eq(pd.frame.normal, Vec3{0., 0., 1.}) && eq(pd.frame.x_dir, Vec3{1., 0., 0.}));
  // A line: origin scaled, direction the VECTOR's DIRECTION normalized, its magnitude 5 ignored.
  const io::StepCurve l = io::step_read_curve(d, mm(), 7);
  CAD_REQUIRE(l.status.error == E::none && l.kind == cad::topo::CurveKind::line);
  CAD_CHECK(eq(l.line.origin, Point3{1.5, -2., 3.}));
  CAD_CHECK(near(l.line.dir, Vec3{std::sqrt(0.5), 0., std::sqrt(0.5)}));
  const io::StepCurve c = io::step_read_curve(d, inch(), 8);
  CAD_REQUIRE(c.status.error == E::none && c.kind == cad::topo::CurveKind::circle);
  CAD_CHECK(eq(c.circle.radius, 2.5 * 25.4) && eq(c.circle.frame.origin, pd.frame.origin));
  const io::StepCurve e1 = io::step_read_curve(d, mm(), 9);
  CAD_REQUIRE(e1.status.error == E::none && e1.kind == cad::topo::CurveKind::ellipse);
  CAD_CHECK(eq(e1.ellipse.major, 4.) && eq(e1.ellipse.minor, 1.));
  CAD_CHECK(eq(e1.ellipse.frame.x_dir, Vec3{1., 0., 0.}) && eq(e1.ellipse.frame.y_dir, Vec3{0., 1., 0.}));
  // The longer axis second: the frame turned a quarter turn about its normal, the axes swapped.
  const io::StepCurve e2 = io::step_read_curve(d, mm(), 10);
  CAD_REQUIRE(e2.status.error == E::none && e2.kind == cad::topo::CurveKind::ellipse);
  CAD_CHECK(eq(e2.ellipse.major, 4.) && eq(e2.ellipse.minor, 1.));
  CAD_CHECK(eq(e2.ellipse.frame.x_dir, Vec3{0., 1., 0.}) && eq(e2.ellipse.frame.y_dir, Vec3{-1., 0., 0.}) &&
            eq(e2.ellipse.frame.normal, Vec3{0., 0., 1.}));
  // SURFACE_CURVE and SEAM_CURVE are their 3D curve.
  const io::StepCurve sc = io::step_read_curve(d, mm(), 11);
  CAD_CHECK(sc.status.error == E::none && sc.kind == cad::topo::CurveKind::circle && eq(sc.circle.radius, 2.5));
  const io::StepCurve sm = io::step_read_curve(d, mm(), 12);
  CAD_CHECK(sm.status.error == E::none && sm.kind == cad::topo::CurveKind::line);
  // Surfaces.
  const io::StepSurface s13 = io::step_read_surface(d, mm(), 13);
  CAD_CHECK(s13.status.error == E::none && s13.kind == cad::topo::SurfaceKind::plane &&
            eq(s13.plane.origin, pl.frame.origin));
  const io::StepSurface s14 = io::step_read_surface(d, inch(), 14);
  CAD_CHECK(s14.status.error == E::none && s14.kind == cad::topo::SurfaceKind::cylinder &&
            eq(s14.cylinder.radius, 3. * 25.4));
  io::StepUnits deg = mm();
  deg.radian = std::numbers::pi / 180.0;
  const io::StepSurface s15 = io::step_read_surface(d, deg, 15);
  CAD_CHECK(s15.status.error == E::none && s15.kind == cad::topo::SurfaceKind::cone &&
            eq(s15.cone.radius, 2.) && eq(s15.cone.half_angle, 30. * (std::numbers::pi / 180.0)));
  const io::StepSurface s16 = io::step_read_surface(d, inch(), 16);
  CAD_CHECK(s16.status.error == E::none && s16.kind == cad::topo::SurfaceKind::sphere &&
            eq(s16.sphere.radius, 7.5 * 25.4));
  const io::StepSurface s17 = io::step_read_surface(d, inch(), 17);
  CAD_CHECK(s17.status.error == E::none && s17.kind == cad::topo::SurfaceKind::torus &&
            eq(s17.torus.major, 10. * 25.4) && eq(s17.torus.minor, 2. * 25.4));
  // A cone may have its apex at the origin (radius 0); the angle here is in radians.
  const io::StepSurface s18 = io::step_read_surface(d, mm(), 18);
  CAD_CHECK(s18.status.error == E::none && s18.kind == cad::topo::SurfaceKind::cone &&
            eq(s18.cone.radius, 0.) && eq(s18.cone.half_angle, 0.5));
  // Integer coordinates and a '+' sign.
  Parsed q;
  parse(q, "#1=CARTESIAN_POINT('',(1,+2,-3));\n");
  const io::StepPoint ip = io::step_read_point(q.d, mm(), 1);
  CAD_CHECK(ip.status.error == E::none && eq(ip.point, Point3{1., 2., -3.}));
}

CAD_TEST(errors) {
  Parsed p;
  parse(p, kGeometry +
               "#50=(CARTESIAN_POINT('',(0.,0.,0.))GEOMETRIC_REPRESENTATION_ITEM());\n"
               "#51=CARTESIAN_POINT('',(0.,0.));\n"
               "#52=CARTESIAN_POINT('',(0.,'a',0.));\n"
               "#53=CARTESIAN_POINT('',(0.,0.,0.),1);\n"
               "#54=DIRECTION('',(0.,0.,0.));\n"
               "#55=AXIS2_PLACEMENT_3D('',#1,#54,$);\n"
               "#56=AXIS2_PLACEMENT_3D('',#1,#3,#3);\n"
               "#57=AXIS2_PLACEMENT_3D('',#1,(0.,0.,1.),$);\n"
               "#58=AXIS2_PLACEMENT_3D('',#2,$,$);\n"
               "#59=CIRCLE('',#5,0.);\n"
               "#60=CIRCLE('',#5,-1.);\n"
               "#61=CIRCLE('',#5,1.E-06);\n"
               "#62=CIRCLE('',#5,'r');\n"
               "#63=CIRCLE('',#58,1.);\n"
               "#64=ELLIPSE('',#5,1.,0.);\n"
               "#65=LINE('',#1,#66);\n"
               "#66=VECTOR('',#54,1.);\n"
               "#67=LINE('',#1,#2);\n"
               "#68=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#1),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);\n"
               "#69=(BOUNDED_CURVE()B_SPLINE_CURVE(1,(#1,#1),.UNSPECIFIED.,.F.,.F.)CURVE());\n"
               "#70=SURFACE_CURVE('',#68,(#40),.CURVE_3D.);\n"
               "#71=SURFACE_CURVE('',#11,(#40),.CURVE_3D.);\n"
               "#72=CONICAL_SURFACE('',#4,2.,0.);\n"
               "#73=CONICAL_SURFACE('',#4,2.,1.5707963267948966);\n"
               "#74=CONICAL_SURFACE('',#4,-1.,0.5);\n"
               "#75=TOROIDAL_SURFACE('',#4,2.,2.);\n"
               "#76=SPHERICAL_SURFACE('',#5,0.);\n"
               "#77=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#1),(#1,#1)),.UNSPECIFIED.,.F.,.F.,.F.,(2),(2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n"
               "#78=PLANE('',#55);\n"
               "#79=CYLINDRICAL_SURFACE('',#5);\n"
               "#80=CIRCLE('',#5,1.E-06,2.);\n"
               "#81=SURFACE_CURVE('',#8,(#40));\n"
               "#82=TOROIDAL_SURFACE('',#4,2.,1.);\n"
               "#83=CYLINDRICAL_SURFACE('',#5,3.,4.);\n");
  const io::StepData& d = p.d;
  // wrong_entity: no such instance, a complex one, another entity.
  CAD_CHECK(status_is(io::step_read_point(d, mm(), 999).status, E::wrong_entity, 999, ""));
  CAD_CHECK(status_is(io::step_read_point(d, mm(), 50).status, E::wrong_entity, 50, "CARTESIAN_POINT"));
  CAD_CHECK(status_is(io::step_read_point(d, mm(), 2).status, E::wrong_entity, 2, "DIRECTION"));
  CAD_CHECK(status_is(io::step_read_direction(d, 1).status, E::wrong_entity, 1, "CARTESIAN_POINT"));
  CAD_CHECK(status_is(io::step_read_placement(d, mm(), 13).status, E::wrong_entity, 13, "PLANE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 999).status, E::wrong_entity, 999, ""));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 999).status, E::wrong_entity, 999, ""));
  // A point where a direction is due, deep in a chain: the deepest instance is named.
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 67).status, E::wrong_entity, 2, "DIRECTION"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 63).status, E::wrong_entity, 2, "DIRECTION"));
  // bad_param.
  CAD_CHECK(status_is(io::step_read_point(d, mm(), 51).status, E::bad_param, 51, "CARTESIAN_POINT"));
  CAD_CHECK(status_is(io::step_read_point(d, mm(), 52).status, E::bad_param, 52, "CARTESIAN_POINT"));
  CAD_CHECK(status_is(io::step_read_point(d, mm(), 53).status, E::bad_param, 53, "CARTESIAN_POINT"));
  CAD_CHECK(status_is(io::step_read_placement(d, mm(), 57).status, E::bad_param, 57, "AXIS2_PLACEMENT_3D"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 62).status, E::bad_param, 62, "CIRCLE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 80).status, E::bad_param, 80, "CIRCLE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 81).status, E::bad_param, 81, "SURFACE_CURVE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 79).status, E::bad_param, 79, "CYLINDRICAL_SURFACE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 83).status, E::bad_param, 83, "CYLINDRICAL_SURFACE"));
  // degenerate: a zero axis, an axis along the ref_direction, a zero line direction, radii.
  CAD_CHECK(status_is(io::step_read_placement(d, mm(), 55).status, E::degenerate, 55, "AXIS2_PLACEMENT_3D"));
  CAD_CHECK(status_is(io::step_read_placement(d, mm(), 56).status, E::degenerate, 56, "AXIS2_PLACEMENT_3D"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 78).status, E::degenerate, 55, "AXIS2_PLACEMENT_3D"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 65).status, E::degenerate, 65, "LINE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 59).status, E::degenerate, 59, "CIRCLE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 60).status, E::degenerate, 60, "CIRCLE"));
  // A radius must be above the uncertainty (strict): 1e-6 is not above 1e-6, but is above 1e-7.
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 61).status, E::degenerate, 61, "CIRCLE"));
  io::StepUnits fine = mm();
  fine.uncertainty = 1e-7;
  CAD_CHECK(io::step_read_curve(d, fine, 61).status.error == E::none);
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 64).status, E::degenerate, 64, "ELLIPSE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 72).status, E::degenerate, 72, "CONICAL_SURFACE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 73).status, E::degenerate, 73, "CONICAL_SURFACE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 74).status, E::degenerate, 74, "CONICAL_SURFACE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 75).status, E::degenerate, 75, "TOROIDAL_SURFACE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 76).status, E::degenerate, 76, "SPHERICAL_SURFACE"));
  // The torus radii against the uncertainty: with 1.0, minor 1 is not above it; with 1e-6 it passes.
  io::StepUnits coarse = mm();
  coarse.uncertainty = 1.0;
  CAD_CHECK(status_is(io::step_read_surface(d, coarse, 82).status, E::degenerate, 82, "TOROIDAL_SURFACE"));
  CAD_CHECK(io::step_read_surface(d, mm(), 82).status.error == E::none);
  // unsupported: named by entity and instance; a SURFACE_CURVE names its 3D curve.
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 68).status, E::unsupported, 68, "B_SPLINE_CURVE_WITH_KNOTS"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 69).status, E::unsupported, 69, "BOUNDED_CURVE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 70).status, E::unsupported, 68, "B_SPLINE_CURVE_WITH_KNOTS"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 71).status, E::unsupported, 11, "SURFACE_CURVE"));
  CAD_CHECK(status_is(io::step_read_curve(d, mm(), 13).status, E::unsupported, 13, "PLANE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 77).status, E::unsupported, 77, "B_SPLINE_SURFACE_WITH_KNOTS"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 8).status, E::unsupported, 8, "CIRCLE"));
  CAD_CHECK(status_is(io::step_read_surface(d, mm(), 42).status, E::unsupported, 42, "GEOMETRIC_REPRESENTATION_CONTEXT"));
  // On an error the value is the default.
  const io::StepCurve bad = io::step_read_curve(d, mm(), 59);
  CAD_CHECK(bad.kind == cad::topo::CurveKind::none);
  const io::StepSurface bads = io::step_read_surface(d, mm(), 72);
  CAD_CHECK(bads.kind == cad::topo::SurfaceKind::none);
}
