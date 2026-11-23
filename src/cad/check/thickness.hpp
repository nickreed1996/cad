// thickness.hpp — the minimum floor and wall thickness checks (checks 3 and 4 of
// docs/algorithms/checks.md; SPEC §5.4 "minimum wall and floor thickness"): how much material is
// behind each floor and wall an op cut.
//
// The two checks and the rule each one fires. Both read the RuleSet the caller passed and both measure
// the same way, so what they report is what the built part's mesh actually is rather than what the op
// was meant to leave:
//   floor_thickness  rules.min_floor, note "min_floor"  the material under a floor an op cut
//   wall_thickness   rules.min_wall,  note "min_wall"   the thickness of a wall an op cut
// A result names the face it measured and carries the number that was measured, what the rule required
// and which rule it came from, so the report line a later task prints and the diff (SPEC §5.6) both have
// what they need from the record alone.
//
// How thickness is measured. cad::mesh::mesh_body(b, kSegmentsPerTurn) is the part's triangle mesh. For
// a face whose role is floor or wall, each of that face's mesh triangles sends one ray: it starts at the
// average of the triangle's three points and runs straight into the material, along
// -cross(p1 - p0, p2 - p0) / |cross(p1 - p0, p2 - p0)| — the mesh triangles wind anticlockwise seen from
// outside (cad/mesh/body_mesh.hpp), so that is the inward normal. A triangle whose cross product does not
// have length > 0 has no direction and sends no ray. cad::mesh::ray_cast gives the nearest hit with
// t > kThicknessStart, and the face's thickness is the smallest hit over all its triangles.
// kThicknessStart is what keeps a ray from meeting the face it started on.
//
// What that cannot see. The ray follows the normal only, so a wall that is thin at an angle is not
// seen. A curved face is measured on its chords — the mesh of a cylinder wall lies inside the true
// surface — so a bore's distance is a little more than the true one. Only the centre of a triangle is
// sampled; a later task may sample more points.
// An end is measured the same way, so an end's thickness is the smallest hit over its whole half circle.
// Next to a plane wall the end's normal points almost the way that wall faces, so an end far from the
// stock side it points at still measures about what the neighbouring wall measures.
//
// Why the roles come from names. The names say which faces an op made (SPEC §3.1): an op names the floor
// and the walls it cuts, so `<op>.floor...` is a floor and `<op>.wall`, `<op>.wall[...]`,
// `<op>.corner[...]`, `<op>.end[...]`, `<op>.bore` are walls, and everything else — a stock face such as
// `stock.top`, whose role is top, bottom or side — is a face no op cut and is not checked. No geometry
// decision is hidden here: the name is the record of intent the op wrote down.
// A pocket names its sides `wall[<side>]`; the round pocket has one wall and no side, so it names that
// wall `wall`, and a bare `wall` is measured as a wall too. A slot pocket names its two half-cylinder
// ends `end[<side>]` (`key_slot.end[+X]`); an end is round where a wall is flat, but the material behind
// it is the same kind, so it is measured as a wall. A role is matched exactly (`wall`, not `wallx`) or
// with the bracket it really has (`end[`, not `end`) because the roles belong to the op types
// (SPEC §3.1.1), the check measures only the roles it knows, and a slot end always carries a side, so a
// later role such as `end_cap` is not measured as a wall by accident.
//
// Order (D-004). One result per checked face, in face index order, and nothing else, so the same part
// gives the same list in the same order in every build. Only + - * /, std::sqrt and std::fabs build the
// numbers (cad/math/vec3.hpp, cad/mesh/ray_cast.hpp), so a thickness is bit-identical across compilers
// and optimisation levels.
//
// Cost: mesh_body once, then one ray_cast per triangle of the checked faces, each ray_cast testing every
// triangle of the mesh — the triangles of the checked faces times all the triangles. For the phase 1
// parts, whose meshes have a few thousand triangles, that is a few thousand squared; an acceleration
// structure is a later task if profiling asks for one.
//
// Thread safety: reads b, names and rules and writes only the vector it returns, so concurrent calls on
// one shared read-only Body are safe.
//
// Only <cstddef>, <cstdint>, <span>, <string>, <string_view>, <vector>, cad/check/result.hpp,
// cad/check/rules.hpp, cad/math/point3.hpp, cad/math/vec3.hpp, cad/mesh/body_mesh.hpp,
// cad/mesh/curved_mesh.hpp, cad/mesh/edge_samples.hpp, cad/mesh/ray_cast.hpp and cad/topo/body.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/edge_samples.hpp"
#include "cad/mesh/ray_cast.hpp"
#include "cad/topo/body.hpp"

namespace cad::check {

// The ray parameter a thickness hit must exceed, in the mesh's length unit. Rays start this far along
// their direction past the triangle they came from (the t_min of cad::mesh::ray_cast), so a ray does not
// meet its own face. Fixed here rather than taken by the check, so every face of a part is measured with
// the same start.
inline constexpr double kThicknessStart = 1e-7;

// What a face is, for these checks: a floor, a wall, or a face no op cut that neither check looks at.
enum class FaceRole : std::uint8_t { other, floor, wall };

// The role of a face from its name.
// In: name, a face's SPEC §3.1 name, e.g. "pocket.floor", "pocket.wall[0]", "seat.wall", "hole.bore",
// "key_slot.end[+X]", "stock.top". Compared exactly and case-sensitively.
// Out: r = the text after the first '.', or other if the name has no '.'; floor if r starts with
// "floor"; wall if r is exactly "wall" (the round pocket's single wall, e.g. "seat.wall"), or r starts
// with "wall[", "corner[", "end[" (a slot pocket's round end, e.g. "key_slot.end[+X]") or "bore"; other
// otherwise. The stock faces ("stock.top", ...) are other — their roles are top, bottom and side — and
// so is a name whose r only starts with "wall" or only starts with "end": "a.walls", "a.wallx[1]",
// "a.wall.b", "a.wall ", "a.end", "a.end_[+X]" and "a.ends[1]" are other, and so is text after a second
// '.' — "a.b.end[+X]" — and "wall" or "end[+X]" with no '.'. Thread safety: pure.
inline FaceRole face_role(std::string_view name) noexcept {
  const std::size_t dot = name.find('.');
  if (dot == std::string_view::npos) return FaceRole::other;
  const std::string_view r = name.substr(dot + 1);
  if (r.starts_with("floor")) return FaceRole::floor;
  if (r == "wall" || r.starts_with("wall[") || r.starts_with("corner[") || r.starts_with("end[") ||
      r.starts_with("bore"))
    return FaceRole::wall;
  return FaceRole::other;
}

// The floor and wall thickness results of a built part: checks 3 and 4, one rule firing per face that
// has a role (see the file header for how a thickness is measured and what it misses).
// In: b, the built part, in its length unit; cad::mesh::mesh_body's precondition applies to it —
// check_topology and check_geometry (cad/topo/validate.hpp) both empty. names, the SPEC §3.1 name of
// every face of b in face index order; precondition: one entry per face, so face f is names[f] and a
// short names is read out of range. rules, the rule set; only min_floor and min_wall are read, both
// millimetres. All three are read only.
// Out: if cad::mesh::mesh_body refuses the part, one result {"mesh", {names[face.index]}, 0.0, 0.0,
// false, "cannot mesh"} and nothing else, where face is the face that failed. Otherwise one result per
// face f with role floor or wall, in face index order: a floor gives rule "floor_thickness", required
// rules.min_floor and note "min_floor", a wall gives "wall_thickness", rules.min_wall and "min_wall";
// entities is {names[f]} and measured the smallest ray hit in the part's length unit, or, when none of
// the face's rays hit anything, measured 0.0, ok false and note "no material behind". A measured
// thickness passes when it is not below what the rule required. Thread safety and cost: file header.
inline std::vector<CheckResult> thickness_results(const cad::topo::Body& b,
                                                  std::span<const std::string> names,
                                                  const RuleSet& rules) {
  std::vector<CheckResult> out;
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, cad::mesh::kSegmentsPerTurn);
  if (cm.error != cad::mesh::CurvedMeshError::none) {
    out.push_back(CheckResult{"mesh", {names[static_cast<std::size_t>(cm.face.index)]}, 0.0, 0.0, false,
                              "cannot mesh"});
    return out;
  }
  for (std::size_t f = 0; f < names.size(); ++f) {
    const FaceRole role = face_role(names[f]);
    if (role == FaceRole::other) continue;
    bool found = false;
    double best = 0.0;
    for (std::size_t i = 0; i < cm.mesh.tris.size(); ++i) {
      if (static_cast<std::size_t>(cm.tri_face[i].index) != f) continue;
      const auto& tri = cm.mesh.tris[i];
      const cad::math::Point3 p0 = cm.mesh.points[tri[0]];
      const cad::math::Point3 p1 = cm.mesh.points[tri[1]];
      const cad::math::Point3 p2 = cm.mesh.points[tri[2]];
      const cad::math::Point3 c{(p0.x + p1.x + p2.x) / 3.0, (p0.y + p1.y + p2.y) / 3.0,
                                (p0.z + p1.z + p2.z) / 3.0};
      const cad::math::Vec3 n = cad::math::cross(p1 - p0, p2 - p0);
      const double len = cad::math::length(n);
      if (!(len > 0.0)) continue;
      const cad::math::Vec3 dir = -n / len;
      const cad::mesh::RayHit h = cad::mesh::ray_cast(cm.mesh, c, dir, kThicknessStart);
      if (!h.hit) continue;
      if (!found || h.t < best) {
        found = true;
        best = h.t;
      }
    }
    const bool wall = role == FaceRole::wall;
    const std::string rule = wall ? "wall_thickness" : "floor_thickness";
    const double required = wall ? rules.min_wall : rules.min_floor;
    const std::string note = wall ? "min_wall" : "min_floor";
    if (!found) {
      out.push_back(CheckResult{rule, {names[f]}, 0.0, required, false, "no material behind"});
      continue;
    }
    out.push_back(CheckResult{rule, {names[f]}, best, required, !(best < required), note});
  }
  return out;
}

}  // namespace cad::check
