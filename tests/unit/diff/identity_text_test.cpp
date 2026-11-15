// identity_text_test.cpp — acceptance tests for T-173: length_text, shift_text and identity_text in
// cad/diff/identity_text.hpp, the text form of the identity diff (docs/algorithms/diff.md, "Identity
// level").
//
// - length_text: "%.3f" with trailing zeros and point trimmed, "-0" as "0";
// - shift_text: one axis ("-2 Z", "3 X", "0.5 Y") when exactly one component is beyond tol, else the
//   three components in parentheses; components within tol count as zero for that choice but are
//   still printed by length_text in the triple;
// - identity_text: one line per change in the order given, each kind's prefix, the moved shift;
//   empty for no changes.
#include "cad/diff/identity_text.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

namespace d = cad::diff;
using cad::math::Vec3;

CAD_TEST(lengths) {
  CAD_CHECK(d::length_text(2.0) == "2");
  CAD_CHECK(d::length_text(-2.0) == "-2");
  CAD_CHECK(d::length_text(3.175) == "3.175");
  CAD_CHECK(d::length_text(0.5) == "0.5");
  CAD_CHECK(d::length_text(1.0 / 3.0) == "0.333");
  CAD_CHECK(d::length_text(2.0 / 3.0) == "0.667");
  CAD_CHECK(d::length_text(-0.0001) == "0");
  CAD_CHECK(d::length_text(0.0) == "0");
  CAD_CHECK(d::length_text(100.0) == "100");
  CAD_CHECK(d::length_text(10.25) == "10.25");
}

CAD_TEST(shifts) {
  const double tol = 1e-6;
  CAD_CHECK(d::shift_text(Vec3{0, 0, -2}, tol) == "-2 Z");
  CAD_CHECK(d::shift_text(Vec3{3, 0, 0}, tol) == "3 X");
  CAD_CHECK(d::shift_text(Vec3{0, 0.5, 0}, tol) == "0.5 Y");
  CAD_CHECK(d::shift_text(Vec3{-0.0, 1e-9, -2}, tol) == "-2 Z");  // tiny components count as zero
  CAD_CHECK(d::shift_text(Vec3{3, -4, 0}, tol) == "(3, -4, 0)");
  CAD_CHECK(d::shift_text(Vec3{1, 2, 3}, tol) == "(1, 2, 3)");
  CAD_CHECK(d::shift_text(Vec3{0.1, 0, 2e-6}, tol) == "(0.1, 0, 0)");  // two beyond tol; printed rounded
  CAD_CHECK(d::shift_text(Vec3{0, 0, 0}, tol) == "(0, 0, 0)");
  CAD_CHECK(d::shift_text(Vec3{0, 0, 5e-7}, tol) == "(0, 0, 0)");
  CAD_CHECK(d::shift_text(Vec3{0, 0, 0.002}, 0.01) == "(0, 0, 0.002)");  // the tolerance is a parameter
}

CAD_TEST(text) {
  const double tol = 1e-6;
  std::vector<d::FaceChange> c;
  CAD_CHECK(d::identity_text(c, tol).empty());
  c.push_back({d::FaceChangeKind::disappeared, "mount[4].bore", Vec3{0, 0, 0}});
  c.push_back({d::FaceChangeKind::moved, "cable_slot.floor", Vec3{0, 0, -2}});
  c.push_back({d::FaceChangeKind::changed, "cable_slot.corner[+X+Y]", Vec3{0, 0, 0}});
  c.push_back({d::FaceChangeKind::moved, "mount[1].bore", Vec3{3, -4, 0}});
  c.push_back({d::FaceChangeKind::appeared, "vent.floor", Vec3{0, 0, 0}});
  CAD_CHECK(d::identity_text(c, tol) ==
            "- mount[4].bore\n"
            "> cable_slot.floor moved -2 Z\n"
            "~ cable_slot.corner[+X+Y]\n"
            "> mount[1].bore moved (3, -4, 0)\n"
            "+ vent.floor\n");
}
