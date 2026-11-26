// reach.hpp — reach_results: check 2 of docs/algorithms/checks.md, the undercut rule of SPEC §5.4
// ("every face of a subtractive op is reachable from its setup's access direction"): can the tool of
// the setup that cut a face get to it by coming along that setup's access direction?
//
// The three rules, for the access direction a of the setup that cut the face.
// A plane face passes when dot(n, a) >= -kReachTol, with n the face's outward normal — the surface
// normal, negated when the face is reversed. A plane facing the tool gives 1 (a pocket floor), a plane
// at right angles to the direction gives 0 (a wall), a face under an overhang gives -1 and fails.
// A cylinder face passes when |dot(axis, a)| >= 1 - kReachTol, the axis being the cylinder's
// frame.normal. Only a cylinder standing along the access direction — a bore, a pocket's corner — is
// left by a tool coming along it. The absolute value is taken because an axis has no direction, so a
// reversed face changes nothing here.
// A cone face is judged in two steps. A cone is left by a tool turning about its own axis — a
// countersink, a chamfer mill, a tapered cutter — so, like a cylinder, its axis has to be along the
// access direction: with d = dot(frame.normal, a), |d| >= 1 - kReachTol, and a cone failing that is
// reported |d| against required 1.0 with note "axis", exactly as the cylinder reports its failure.
// Then, unlike a cylinder, it has a side that faces the tool and one that faces away. A cone's own
// normal (pointing away from the axis) has the component -sin(half_angle) along frame.normal, the same
// at every point; the face's outward normal is that, negated when the face is reversed. So the outward
// normal's component along the access direction is sin(half_angle) * d for a reversed face and
// -sin(half_angle) * d otherwise — one number for the whole face, the same test a plane gets: pass when
// it is >= -kReachTol, note "access" when it passes and "undercut" when it does not. A countersink cut
// from +Z is a reversed cone that opens upward (frame.normal = +Z): m = +sin(half_angle), reachable.
// The same countersink checked from -Z gives -sin(half_angle): an undercut. A taper on a shaft that
// narrows toward +Z is an unreversed cone whose frame.normal is -Z (it opens downward): from +Z, d = -1
// and m = +sin(half_angle), reachable.
// A face on any other surface kind fails with note "surface": a face this check cannot judge must not
// pass silently.
//
// Why the normal alone decides it. A tool with a flat end and straight sides driven along the access
// direction leaves faces that face it and faces running parallel to its axis, and nothing else; a
// plane tilted away from both needs a tool that reaches under material. What this does not see: a face
// that does face the tool but sits behind other material further along the direction — telling those
// apart needs rays, a later task. Why the cylinder rule: the side of an end mill or a drill sweeps
// cylinders around the tool's own axis only.
//
// Why a tolerance: an access direction and a face normal are both computed, so a wall exactly at right
// angles to the direction gives a dot product a few 1e-17 either side of zero rather than zero.
//
// Who supplies the directions: the caller. Which op cut which face and what that op's setup was are
// the caller's to know, so the directions arrive in a span and nothing here reads a face name.
// access[f] is a unit vector pointing from the part toward the tool ("access +Z" is {0, 0, 1}), or
// {0, 0, 0} for a face that is not checked — a stock face no op cut.
//
// Order (D-004): one result per checked face, passing or not, in face index order, and nothing else.
//
// Cost: one dot product per checked face, O(faces).
//
// Thread safety: reads b, names and access and writes only the vector it returns, so concurrent calls
// on one shared read-only Body are safe.
//
// Only <cmath>, <cstddef>, <span>, <string>, <vector>, cad/check/result.hpp, cad/geom/cone.hpp,
// cad/geom/cylinder.hpp, cad/geom/plane.hpp, cad/math/vec3.hpp and cad/topo/body.hpp.
#pragma once

#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::check {

// How far below zero a plane's dot product, and below one a cylinder's, may fall and still pass. An
// access direction and a face normal are both computed, so a wall exactly at right angles to the
// direction gives a dot product a few 1e-17 either side of zero rather than exactly zero.
inline constexpr double kReachTol = 1e-9;

// The reachability results of a built part: check 2, one result per face the caller asks about,
// passing or not (see the file header for the three rules, what they cannot see and who supplies the
// directions).
// In: b, the built part; names, the SPEC §3.1 name of every face in face index order, so names[f] is
// the name of face f; access, the access direction of the setup of the op that cut each face, in the
// same order — a unit vector pointing from the part toward the tool, or {0, 0, 0} for a face that is
// not to be checked. All three are read only. The walk runs f = 0, 1, ... and stops at the first f not
// below names.size(), access.size() and b.faces.size(), so a short names or access checks only the
// faces it covers.
// Out, in face index order, with rule "reach" and entities {names[f]} on every result:
// 1. face f is skipped when access[f] has no direction — skip unless std::fabs(a.x) > 0.0 ||
//    std::fabs(a.y) > 0.0 || std::fabs(a.z) > 0.0, so -0.0 counts as zero and 1e-300 does not — and
//    when the face is not alive.
// 2. a plane face gives measured = dot(the plane's normal, access), negated when the face is reversed,
//    required 0.0, ok when measured >= -kReachTol, note "access" when it passes and "undercut" when it
//    does not.
// 3. a cylinder face gives measured = std::fabs(dot(the cylinder's frame.normal, access)) — an axis has
//    no direction, and the face's reversed flag is not read — required 1.0, ok when measured >=
//    1.0 - kReachTol, note "access" when it passes and "axis" when it does not.
// 4. a cone face gives d = dot(the cone's frame.normal, access). Unless std::fabs(d) >=
//    1.0 - kReachTol the result is measured std::fabs(d), required 1.0, ok false, note "axis".
//    Otherwise it is measured std::sin(the cone's half_angle) * d, negated when the face is not
//    reversed, required 0.0, ok when measured >= -kReachTol, note "access" when it passes and
//    "undercut" when it does not.
// 5. a face on any other surface kind gives measured 0.0, required 0.0, ok false, note "surface".
// Cost and thread safety: file header.
inline std::vector<CheckResult> reach_results(const cad::topo::Body& b,
                                              std::span<const std::string> names,
                                              std::span<const cad::math::Vec3> access) {
  std::vector<CheckResult> out;
  for (std::size_t f = 0; f < names.size() && f < access.size() && f < b.faces.size(); ++f) {
    const cad::topo::Face& face = b.faces[f];
    const cad::math::Vec3 a = access[f];
    if (!(std::fabs(a.x) > 0.0 || std::fabs(a.y) > 0.0 || std::fabs(a.z) > 0.0)) continue;
    if (!face.alive) continue;
    if (face.surface.kind == cad::topo::SurfaceKind::plane) {
      const cad::geom::Plane& pl = b.planes[face.surface.index];
      const double d = cad::math::dot(pl.normal, a);
      const double m = face.reversed ? -d : d;
      const bool ok = m >= -kReachTol;
      out.push_back(CheckResult{"reach", {names[f]}, m, 0.0, ok, ok ? "access" : "undercut"});
    } else if (face.surface.kind == cad::topo::SurfaceKind::cylinder) {
      const cad::geom::Cylinder& cy = b.cylinders[face.surface.index];
      const double m = std::fabs(cad::math::dot(cy.frame.normal, a));
      const bool ok = m >= 1.0 - kReachTol;
      out.push_back(CheckResult{"reach", {names[f]}, m, 1.0, ok, ok ? "access" : "axis"});
    } else if (face.surface.kind == cad::topo::SurfaceKind::cone) {
      const cad::geom::Cone& co = b.cones[face.surface.index];
      const double d = cad::math::dot(co.frame.normal, a);
      if (!(std::fabs(d) >= 1.0 - kReachTol)) {
        out.push_back(CheckResult{"reach", {names[f]}, std::fabs(d), 1.0, false, "axis"});
      } else {
        const double side = std::sin(co.half_angle) * d;
        const double m = face.reversed ? side : -side;
        const bool ok = m >= -kReachTol;
        out.push_back(CheckResult{"reach", {names[f]}, m, 0.0, ok, ok ? "access" : "undercut"});
      }
    } else {
      out.push_back(CheckResult{"reach", {names[f]}, 0.0, 0.0, false, "surface"});
    }
  }
  return out;
}

}  // namespace cad::check
