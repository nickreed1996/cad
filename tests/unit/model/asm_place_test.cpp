// asm_place_test.cpp — acceptance tests for T-326: instance_transform in cad/model/asm_place.hpp
// (D-032): an instance's at(...) and rotate(...) expressions turned into a transform.
//
// - the translation in millimetres with units and parameters; no rotation gives the identity;
// - quarter turns about each axis are exact matrices of 0, 1 and -1; other angles use cos and sin;
// - the part turns about its own origin and is then moved;
// - errors: eval, not_length, not_angle, with the expression; the order of the checks.
#include "cad/model/asm_place.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/transform.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using E = m::PlaceError;

namespace {

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

struct Got {
  l::SyntaxTree t;
  m::InstanceRecord rec;
  m::Placement p;
  bool ok = false;
};

// The placement of the one instance `inst` of part `b` in an assembly in `units` with `params`.
Got place(std::string_view inst, std::string_view units = "mm", std::string_view params = "") {
  Got g;
  const std::string src = "assembly \"a\" {\n  units " + std::string(units) + "\n" + std::string(params) +
                          "  use part b from \"b.part\"\n  instance b \"i\" " + std::string(inst) + "\n}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), g.t, d)) return g;
  const m::UsesResult u = m::collect_uses(g.t, g.t.root);
  const m::InstancesResult in = m::collect_instances(g.t, g.t.root, u.uses);
  const m::ParamsResult ps = m::collect_params(g.t, g.t.root);
  const m::FileUnits fu = m::file_units(g.t, g.t.root);
  if (in.error != m::InstancesError::none || in.instances.size() != 1 || ps.error != m::ParamError::none ||
      fu.error != m::UnitsError::none) {
    return g;
  }
  g.rec = in.instances[0];
  g.p = m::instance_transform(g.t.exprs, g.rec, ps.params, fu.factor);
  g.ok = true;
  return g;
}

// The nine entries of the linear part and the three of the translation, bit for bit.
bool is(const m::Placement& p, const double (&lin)[9], double x, double y, double z) {
  if (p.error != E::none) return false;
  for (std::size_t i = 0; i < 9; ++i) {
    if (!same(p.transform.linear.m[i / 3][i % 3], lin[i])) return false;
  }
  return same(p.transform.translation.x, x) && same(p.transform.translation.y, y) && same(p.transform.translation.z, z);
}

const double kI[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

// A failure leaves the identity transform.
bool failed(const Got& g, E e) {
  if (!g.ok || g.p.error != e) return false;
  for (std::size_t i = 0; i < 9; ++i) {
    if (!same(g.p.transform.linear.m[i / 3][i % 3], kI[i])) return false;
  }
  return same(g.p.transform.translation.x, 0.0) && same(g.p.transform.translation.y, 0.0) &&
         same(g.p.transform.translation.z, 0.0);
}

std::string sx(const Got& g, l::ExprId e) { return l::to_sexpr(g.t.exprs, e); }

}  // namespace

CAD_TEST(the_enum) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::eval) == 1 && static_cast<int>(E::not_length) == 2 &&
            static_cast<int>(E::not_angle) == 3);
}

CAD_TEST(the_translation) {
  {
    const Got g = place("at(0, 0, 0)");
    CAD_REQUIRE(g.ok);
    CAD_CHECK(is(g.p, kI, 0.0, 0.0, 0.0) && g.p.expr == 0u && g.p.eval.error == m::EvalError::none);
  }
  CAD_CHECK(is(place("at(200, -30.5, 7)").p, kI, 200.0, -30.5, 7.0));
  CAD_CHECK(is(place("at(1cm, 2in, 3 * 4mm)").p, kI, 10.0, 50.8, 12.0));
  // a plain number is in the file's unit; a number with a unit is not scaled again
  CAD_CHECK(is(place("at(1, 2mm, 3cm)", "in").p, kI, 25.4, 2.0, 30.0));
  CAD_CHECK(is(place("at(w, w / 2, -h)", "mm", "  param w = 120\n  param h = 2cm\n").p, kI, 120.0, 60.0, -20.0));
  CAD_CHECK(is(place("at(w, 0, 0)", "cm", "  param w = 12\n").p, kI, 120.0, 0.0, 0.0));
}

CAD_TEST(quarter_turns_are_exact) {
  const double z90[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
  const double z180[9] = {-1, 0, 0, 0, -1, 0, 0, 0, 1};
  const double z270[9] = {0, 1, 0, -1, 0, 0, 0, 0, 1};
  const double x90[9] = {1, 0, 0, 0, 0, -1, 0, 1, 0};
  const double x180[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
  const double y90[9] = {0, 0, 1, 0, 1, 0, -1, 0, 0};
  const double y270[9] = {0, 0, -1, 0, 1, 0, 1, 0, 0};
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 90deg)").p, z90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 180deg)").p, z180, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 270deg)").p, z270, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, -90deg)").p, z270, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, -180deg)").p, z180, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, -270deg)").p, z90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 0deg)").p, kI, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 360deg)").p, kI, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, -360deg)").p, kI, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 450deg)").p, z90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 3600deg + 180deg)").p, z180, 1.0, 2.0, 3.0));
  // multiples whose radians are a few rounding errors off a whole number of quarter turns
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 990deg)").p, z270, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, -1170deg)").p, z270, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, -180000deg)").p, kI, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 179730deg)").p, z90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 1.5707963267948966rad)").p, z90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, 3.141592653589793rad)").p, z180, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Z, a * 2)", "mm", "  param a = 45deg\n").p, z90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(X, 90deg)").p, x90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(X, 180deg)").p, x180, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Y, 90deg)").p, y90, 1.0, 2.0, 3.0));
  CAD_CHECK(is(place("at(1, 2, 3) rotate(Y, -90deg)").p, y270, 1.0, 2.0, 3.0));
  // the file's length unit does not touch an angle
  CAD_CHECK(is(place("at(0, 0, 0) rotate(Z, 90deg)", "in").p, z90, 0.0, 0.0, 0.0));
}

CAD_TEST(other_angles) {
  const double a = 30.0 * 0.017453292519943295;
  const double c = std::cos(a);
  const double s = std::sin(a);
  {
    const double z[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    CAD_CHECK(is(place("at(5, 0, 0) rotate(Z, 30deg)").p, z, 5.0, 0.0, 0.0));
    const double x[9] = {1, 0, 0, 0, c, -s, 0, s, c};
    CAD_CHECK(is(place("at(5, 0, 0) rotate(X, 30deg)").p, x, 5.0, 0.0, 0.0));
    const double y[9] = {c, 0, s, 0, 1, 0, -s, 0, c};
    CAD_CHECK(is(place("at(5, 0, 0) rotate(Y, 30deg)").p, y, 5.0, 0.0, 0.0));
  }
  {  // close to a quarter turn but not one: cos and sin, not the exact matrix
    const double b = 90.001 * 0.017453292519943295;
    const double z[9] = {std::cos(b), -std::sin(b), 0, std::sin(b), std::cos(b), 0, 0, 0, 1};
    CAD_CHECK(is(place("at(0, 0, 0) rotate(Z, 90.001deg)").p, z, 0.0, 0.0, 0.0));
  }
}

CAD_TEST(turned_about_its_own_origin_then_moved) {
  const Got g = place("at(200, 0, 0) rotate(Z, 180deg)");
  CAD_REQUIRE(g.ok && g.p.error == E::none);
  const cad::math::Point3 q = cad::math::apply(g.p.transform, cad::math::Point3{10.0, 20.0, 5.0});
  CAD_CHECK(same(q.x, 190.0) && same(q.y, -20.0) && same(q.z, 5.0));
  const cad::math::Point3 o = cad::math::apply(g.p.transform, cad::math::Point3{0.0, 0.0, 0.0});
  CAD_CHECK(same(o.x, 200.0) && same(o.y, 0.0) && same(o.z, 0.0));
  const Got h = place("at(0, 0, 50) rotate(X, 90deg)");
  CAD_REQUIRE(h.ok && h.p.error == E::none);
  const cad::math::Point3 r = cad::math::apply(h.p.transform, cad::math::Point3{1.0, 2.0, 3.0});
  CAD_CHECK(same(r.x, 1.0) && same(r.y, -3.0) && same(r.z, 52.0));
}

CAD_TEST(what_is_refused) {
  {  // an unknown name in the second coordinate
    const Got g = place("at(1, nope + 1, 3)");
    CAD_CHECK(failed(g, E::eval) && g.p.expr == g.rec.at[1] && g.p.eval.error == m::EvalError::unknown_name &&
              sx(g, g.p.eval.at) == "nope");
  }
  {  // an angle where a length belongs
    const Got g = place("at(1, 2, 30deg)");
    CAD_CHECK(failed(g, E::not_length) && g.p.expr == g.rec.at[2] && g.p.eval.error == m::EvalError::none);
  }
  CAD_CHECK(failed(place("at(1mm * 1mm, 2, 3)"), E::not_length));
  {  // a length too large for a double once in millimetres
    const Got g = place("at(0, 1e308, 0)", "m");
    CAD_CHECK(failed(g, E::not_length) && g.p.expr == g.rec.at[1]);
  }
  {  // the angle: an unknown name, a plain number, a length
    const Got g = place("at(1, 2, 3) rotate(Z, turn)");
    CAD_CHECK(failed(g, E::eval) && g.p.expr == g.rec.angle && g.p.eval.error == m::EvalError::unknown_name);
    const Got n = place("at(1, 2, 3) rotate(Z, 90)");
    CAD_CHECK(failed(n, E::not_angle) && n.p.expr == n.rec.angle && n.p.eval.error == m::EvalError::none);
    CAD_CHECK(failed(place("at(1, 2, 3) rotate(Z, 90mm)"), E::not_angle));
    CAD_CHECK(failed(place("at(1, 2, 3) rotate(Z, 1.5707963267948966)"), E::not_angle));
  }
  {  // the order: the coordinates in order, then the angle; eval before the kind of quantity
    const Got g = place("at(1deg, nope, 3) rotate(Z, 90)");
    CAD_CHECK(failed(g, E::not_length) && g.p.expr == g.rec.at[0]);
    const Got h = place("at(1, nope, 3deg) rotate(Z, 90)");
    CAD_CHECK(failed(h, E::eval) && h.p.expr == h.rec.at[1]);
    const Got k = place("at(1, 2, 3deg) rotate(Z, nope)");
    CAD_CHECK(failed(k, E::not_length) && k.p.expr == k.rec.at[2]);
  }
}

CAD_TEST(the_two_helpers) {
  double c = 9.0;
  double s = 9.0;
  m::detail::turn_cos_sin(0.0, c, s);
  CAD_CHECK(same(c, 1.0) && same(s, 0.0));
  m::detail::turn_cos_sin(-0.0, c, s);
  CAD_CHECK(same(c, 1.0) && same(s, 0.0));
  m::detail::turn_cos_sin(3.141592653589793, c, s);
  CAD_CHECK(same(c, -1.0) && same(s, 0.0));
  m::detail::turn_cos_sin(-1.5707963267948966, c, s);
  CAD_CHECK(same(c, 0.0) && same(s, -1.0));
  m::detail::turn_cos_sin(1.5707963267948966 * 5.0, c, s);
  CAD_CHECK(same(c, 0.0) && same(s, 1.0));
  // just outside the snap: one part in 1e12 off a quarter turn
  const double off = 1.5707963267948966 * (1.0 + 1e-12);
  m::detail::turn_cos_sin(off, c, s);
  CAD_CHECK(same(c, std::cos(off)) && same(s, std::sin(off)) && !same(c, 0.0));
  // a huge angle is never snapped
  const double big = 1.5707963267948966 * 4194304.0;
  m::detail::turn_cos_sin(big, c, s);
  CAD_CHECK(same(c, std::cos(big)) && same(s, std::sin(big)));
  const double under = 1.5707963267948966 * 1048572.0;  // 4 * 262143 quarter turns: snapped
  m::detail::turn_cos_sin(under, c, s);
  CAD_CHECK(same(c, 1.0) && same(s, 0.0));
  m::detail::turn_cos_sin(1.0, c, s);
  CAD_CHECK(same(c, std::cos(1.0)) && same(s, std::sin(1.0)));
  const cad::math::Mat3 r = m::detail::axis_rotation(1, 0.25, 0.5);
  const double want[9] = {0.25, 0, 0.5, 0, 1, 0, -0.5, 0, 0.25};
  for (std::size_t i = 0; i < 9; ++i) CAD_CHECK(same(r.m[i / 3][i % 3], want[i]));
}
