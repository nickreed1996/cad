// identity_diff_test.cpp — acceptance tests for T-172: identity_diff in cad/diff/identity_diff.hpp,
// the identity level of the diff (SPEC §7.1; docs/algorithms/diff.md, "Identity level").
//
// - hand-built bodies (only faces and their surfaces): a plane moved along its normal (shift n * d),
//   a reversed plane (outward normal), a plane sliding within itself (no change), a plane turned
//   (changed), within-tolerance offsets (no change); a cylinder moved across its axis (shift without
//   the along-axis part), along its axis (no change), an antiparallel axis (no change), a different
//   radius, sense or axis (changed); different surface kinds (changed); disappeared in old face order,
//   then appeared in new face order; dead faces ignored; the first face of a repeated name;
// - SPEC §0's bracket with cable_slot depth 8 then 10: exactly cable_slot.floor moved (0, 0, -2).
#include "cad/diff/identity_diff.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace d = cad::diff;
namespace geom = cad::geom;
namespace topo = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using d::FaceChangeKind;

namespace {

const double kTol = 1e-6;

struct Part {
  topo::Body body;
  std::vector<std::string> names;
};

void add_plane(Part& p, const std::string& name, Point3 origin, Vec3 normal, bool reversed = false,
               bool alive = true) {
  geom::Plane pl;
  pl.origin = origin;
  pl.normal = normal;
  topo::Face f;
  f.surface = topo::add_surface(p.body, pl);
  f.reversed = reversed;
  f.alive = alive;
  p.body.faces.push_back(f);
  p.names.push_back(name);
}

void add_cylinder(Part& p, const std::string& name, Point3 origin, Vec3 axis, double radius,
                  bool reversed = true) {
  geom::Cylinder c;
  c.frame.origin = origin;
  c.frame.normal = axis;
  c.radius = radius;
  topo::Face f;
  f.surface = topo::add_surface(p.body, c);
  f.reversed = reversed;
  p.body.faces.push_back(f);
  p.names.push_back(name);
}

std::vector<d::FaceChange> diff(const Part& a, const Part& b) {
  return d::identity_diff(a.body, a.names, b.body, b.names, kTol);
}

bool near(Vec3 v, Vec3 w) { return std::fabs(v.x - w.x) <= 1e-12 && std::fabs(v.y - w.y) <= 1e-12 && std::fabs(v.z - w.z) <= 1e-12; }

}  // namespace

CAD_TEST(planes) {
  Part a;
  Part b;
  add_plane(a, "floor", Point3{0, 0, 11}, Vec3{0, 0, 1});
  add_plane(b, "floor", Point3{5, 5, 9}, Vec3{0, 0, 1});  // moved down 2; origin elsewhere in the plane
  add_plane(a, "wall", Point3{30, 24, 0}, Vec3{0, 1, 0}, true);
  add_plane(b, "wall", Point3{70, 21, 3}, Vec3{0, 1, 0}, true);  // reversed: outward normal -Y; moved -3 Y
  add_plane(a, "side", Point3{0, 0, 0}, Vec3{1, 0, 0});
  add_plane(b, "side", Point3{0, 40, -7}, Vec3{1, 0, 0});  // slid within itself: no change
  add_plane(a, "tilt", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(b, "tilt", Point3{0, 0, 0}, Vec3{0, 0.6, 0.8});  // turned
  add_plane(a, "flip", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(b, "flip", Point3{0, 0, 0}, Vec3{0, 0, 1}, true);  // reversed: the outward normal turned
  add_plane(a, "tiny", Point3{0, 0, 5}, Vec3{0, 0, 1});
  add_plane(b, "tiny", Point3{0, 0, 5 + 5e-7}, Vec3{0, 0, 1});  // under tol
  add_plane(a, "tinyturn", Point3{0, 0, 5}, Vec3{0, 0, 1});
  add_plane(b, "tinyturn", Point3{0, 0, 5}, Vec3{0, 5e-7, 1});  // normal within tol
  const std::vector<d::FaceChange> c = diff(a, b);
  CAD_REQUIRE(c.size() == 4);
  CAD_CHECK(c[0].kind == FaceChangeKind::moved && c[0].name == "floor" && near(c[0].shift, Vec3{0, 0, -2}));
  CAD_CHECK(c[1].kind == FaceChangeKind::moved && c[1].name == "wall" && near(c[1].shift, Vec3{0, -3, 0}));
  CAD_CHECK(c[2].kind == FaceChangeKind::changed && c[2].name == "tilt");
  CAD_CHECK(c[3].kind == FaceChangeKind::changed && c[3].name == "flip");
  CAD_CHECK(near(c[2].shift, Vec3{0, 0, 0}) && near(c[3].shift, Vec3{0, 0, 0}));
}

CAD_TEST(cylinders) {
  Part a;
  Part b;
  add_cylinder(a, "bore", Point3{10, 10, 0}, Vec3{0, 0, 1}, 2.1);
  add_cylinder(b, "bore", Point3{13, 6, 7}, Vec3{0, 0, 1}, 2.1);  // across (3, -4); along 7 ignored
  add_cylinder(a, "along", Point3{0, 0, 0}, Vec3{0, 0, 1}, 1);
  add_cylinder(b, "along", Point3{0, 0, 9}, Vec3{0, 0, -1}, 1);  // along the axis, antiparallel: same
  add_cylinder(a, "radius", Point3{0, 0, 0}, Vec3{0, 0, 1}, 1);
  add_cylinder(b, "radius", Point3{0, 0, 0}, Vec3{0, 0, 1}, 1.5);
  add_cylinder(a, "sense", Point3{0, 0, 0}, Vec3{0, 0, 1}, 1, true);
  add_cylinder(b, "sense", Point3{0, 0, 0}, Vec3{0, 0, 1}, 1, false);
  add_cylinder(a, "axis", Point3{0, 0, 0}, Vec3{0, 0, 1}, 1);
  add_cylinder(b, "axis", Point3{0, 0, 0}, Vec3{1, 0, 0}, 1);
  add_cylinder(a, "kind", Point3{13, 6, 0}, Vec3{0, 0, 1}, 2.1, false);  // new "bore"'s cylinder, the plane's sense
  add_plane(b, "kind", Point3{0, 0, 0}, Vec3{0, 0, 1});
  const std::vector<d::FaceChange> c = diff(a, b);
  CAD_REQUIRE(c.size() == 5);
  CAD_CHECK(c[0].kind == FaceChangeKind::moved && c[0].name == "bore" && near(c[0].shift, Vec3{3, -4, 0}));
  CAD_CHECK(c[1].kind == FaceChangeKind::changed && c[1].name == "radius");
  CAD_CHECK(c[2].kind == FaceChangeKind::changed && c[2].name == "sense");
  CAD_CHECK(c[3].kind == FaceChangeKind::changed && c[3].name == "axis");
  CAD_CHECK(c[4].kind == FaceChangeKind::changed && c[4].name == "kind");
}

CAD_TEST(appeared_disappeared) {
  Part a;
  Part b;
  add_plane(a, "gone2", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(a, "kept", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(a, "dead_old", Point3{0, 0, 0}, Vec3{0, 0, 1}, false, false);  // dead: ignored
  add_plane(a, "gone1", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(a, "revived", Point3{0, 0, 0}, Vec3{0, 0, 1}, false, false);  // dead in old, live in new
  add_plane(b, "new_b", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(b, "kept", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(b, "gone1", Point3{0, 0, 0}, Vec3{0, 0, 1}, false, false);  // dead in new: disappeared
  add_plane(b, "new_a", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(b, "revived", Point3{0, 0, 0}, Vec3{0, 0, 1});
  add_plane(b, "new_b", Point3{0, 0, 99}, Vec3{0, 0, 1});  // a repeated name: one appearance
  const std::vector<d::FaceChange> c = diff(a, b);
  CAD_REQUIRE(c.size() == 5);
  CAD_CHECK(c[0].kind == FaceChangeKind::disappeared && c[0].name == "gone2");
  CAD_CHECK(c[1].kind == FaceChangeKind::disappeared && c[1].name == "gone1");
  CAD_CHECK(c[2].kind == FaceChangeKind::appeared && c[2].name == "new_b");
  CAD_CHECK(c[3].kind == FaceChangeKind::appeared && c[3].name == "new_a");
  CAD_CHECK(c[4].kind == FaceChangeKind::appeared && c[4].name == "revived");
}

CAD_TEST(repeated_name_first_face) {
  Part a;
  Part b;
  add_plane(a, "x", Point3{0, 0, 1}, Vec3{0, 0, 1});
  add_plane(a, "x", Point3{0, 0, 50}, Vec3{0, 0, 1});
  add_plane(b, "x", Point3{0, 0, 50}, Vec3{0, 0, 1}, false, false);  // dead: skipped
  add_plane(b, "x", Point3{0, 0, 1}, Vec3{0, 0, 1});
  add_plane(b, "x", Point3{0, 0, 3}, Vec3{0, 0, 1});
  const std::vector<d::FaceChange> c = diff(a, b);
  // Old face 0 matches new face 1 (the first live "x"): unchanged. Old face 1 (second "x") is also
  // compared with new face 1: moved by -49.
  CAD_REQUIRE(c.size() == 1);
  CAD_CHECK(c[0].kind == FaceChangeKind::moved && near(c[0].shift, Vec3{0, 0, -49}));
  CAD_CHECK(diff(b, b).size() == 1);  // b's second live "x" also matches its first one
  CAD_CHECK(diff(Part{}, Part{}).empty());
}

namespace {

cad::model::PartState build(const std::string& depth) {
  const std::string src =
      "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
      "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
      "    depth " + depth + "\n    corner_radius 3\n  }\n"
      "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  const cad::model::BuildResult r = cad::model::build_part(tree, tree.root, kTol);
  CAD_CHECK(r.error == cad::model::BuildError::none);
  return r.state;
}

}  // namespace

CAD_TEST(bracket_slot_deeper) {
  const cad::model::PartState a = build("8");
  const cad::model::PartState b = build("10");
  const std::vector<d::FaceChange> c = d::identity_diff(a.body, a.names, b.body, b.names, kTol);
  CAD_REQUIRE(c.size() == 1);
  CAD_CHECK(c[0].kind == FaceChangeKind::moved && c[0].name == "cable_slot.floor");
  CAD_CHECK(near(c[0].shift, Vec3{0, 0, -2}));
  CAD_CHECK(d::identity_diff(a.body, a.names, a.body, a.names, kTol).empty());
}
