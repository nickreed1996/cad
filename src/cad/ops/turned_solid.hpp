// A turned solid: the solid a profile makes when revolved about one axis — cylinders and cones
// stacked along that axis, their walls meeting either at a flat shoulder or at a circle the two walls
// share, with no shoulder between them. `op revolve` builds this solid (D-022, D-023).
//
//   make_turned_solid(Plane{}, 0, 0, {{9, 10, 1}, {10, 10, 20}, {10, 9, 1}}, 1e-6)
//   // a shaft of radius 10 with a 1 mm chamfer at each end: 5 faces —
//   // wall 0 (cone), start, wall 1 (cylinder), wall 2 (cone), end
//
// The construction is make_shaft_solid's (see "cad/ops/shaft_solid.hpp"): the same helper lambdas, the
// same calls in the same order, the same shoulder (radial edge, mef, kemr), the same flipped frames.
// Only what differs is described here.
//
// The sections. Section i runs from radius r0 to radius r1 over `length`, starting where section i-1
// ended. A wall whose two radii are equal is a cylinder, one whose radii differ a cone.
//
// The joins. Neighbouring sections meet at a flat shoulder annulus, as in make_shaft_solid, or at the
// one circle they share, with no shoulder and no face between them; either side of a shared circle may
// be a cylinder or a cone. Where a section starts and whether it is a cylinder are therefore decided
// by the radii the solid is BUILT with: a section that starts within tol of the radius the section
// below ended with starts exactly there, and a section whose end is within tol of its start is a
// cylinder of its start radius. The comparison is against where the last section ended rather than the
// radius it was asked for, so a snapped radius cannot drift: what section i-1 was built to end with is
// exactly what section i starts at.
//
// The cone's frame. A Cone opens toward its frame's normal, so the frame is put at the narrow end of
// the wall and its radius is the narrow radius: a widening wall gets frame_up(z) and the radius it
// starts with, a narrowing wall frame_down(ztop) and the radius it ends with. The half angle is the
// angle between a generator and the axis — atan2 of the difference of the two radii over the length —
// and both arguments are positive, so it is strictly between 0 and pi/2.
//
// Which face is which: faces[FaceId::index] of the result, recorded as each face gets its surface —
// the start {start, 0}, section i's wall {wall, i}, a shoulder after section i {shoulder, i}, the end
// {end, n - 1}. A stair of all-cylinder sections gives wall 0, start, shoulder 0, wall 1, shoulder 1,
// wall 2, ..., end: the face order of make_shaft_solid, whose body for such a stair is this one record
// for record.
//
// What is refused. A radius of a section at or below tol: a wall reaching the axis would need the
// cone's apex as a vertex of the solid. A cylinder joined to a cylinder with no shoulder: one
// cylindrical surface cut in two.
//
// Cost: O(sections). Thread safety: builds and returns a new Body; reads base and sections only.
//
// Reproducibility (D-004): std::atan2 comes from the platform's C library, so a half angle, and the
// cone surface a cone wall gets, may differ in the last bit between C libraries. Everything else is
// made from base's own vectors with point_at and line_through, as in shaft_solid.hpp.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace cad::ops {

// One section of a turned solid: the radius it starts with, the radius it ends with and its length
// along the axis, in mm. Equal radii make a cylinder, different ones a cone.
struct TurnSection {
  double r0 = 0.0;
  double r1 = 0.0;
  double length = 0.0;
};

// Why make_turned_solid refused its input; checked in this order, the first that applies.
enum class TurnedSolidError : std::uint8_t {
  none,
  bad_tolerance,  // tol is not finite and > 0
  bad_center,     // cu or cv is not finite
  no_sections,    // sections is empty
  bad_radius,     // a section's r0 or r1 is not finite and > tol         (section = its index)
  bad_length,     // a section's length is not finite and > tol           (section = its index)
  same_radius,    // a cylinder joined to a cylinder with no shoulder     (section = the second)
};

// What a face of the solid is.
enum class TurnFaceKind : std::uint8_t { wall, start, shoulder, end };

// One face: its kind and a section index — for a wall its own section, for a shoulder the section it
// closes (the one below it), for the start 0, for the end the last section.
struct TurnFace {
  TurnFaceKind kind = TurnFaceKind::wall;
  std::uint32_t section = 0;
};

// On success error == none, section == 0, body is the solid and faces[f] says what face f is
// (faces.size() == body.faces.size()). Otherwise body and faces are empty and section is the index of
// the section the error names (0 for the first three errors).
struct TurnedSolidBuild {
  TurnedSolidError error = TurnedSolidError::none;
  std::uint32_t section = 0;
  cad::topo::Body body;
  std::vector<TurnFace> faces;
};

// The turned solid whose walls are `sections`, growing from the base plane along base.normal, section
// 0 first: n walls plus the start, the end and one shoulder for each join that is a shoulder. The wall
// of section i is the cylinder of radius rs[i] over that section's length, or the cone that starts at
// radius rs[i] and ends at re[i] (see the file header for how those two radii come from a section and
// for the cone's frame).
//
// Inputs: base is the plane the solid starts in; (cu, cv) is its axis in base's coordinates, u along
// base.x_dir and v along base.y_dir; the radii, lengths and `tol` are lengths in the same units as
// base.origin. `tol` is the body tolerance and is taken by every vertex and edge, so it must be finite
// and > 0; every section's r0, r1 and length must be finite and > tol; cu and cv must be finite. A NaN
// in any of those gives its own error, so no NaN reaches the geometry. `base` itself is not checked: a
// non-finite value in it reaches the points, the surfaces and the curves.
//
// Returns error == none, the solid in body and faces[f] saying what face f is, or the first error that
// applies (see TurnedSolidError, in its order) with the section that caused it and body and faces
// empty. The Euler calls below all succeed for input that passes the checks, so none of their failures
// is reported.
//
// Cost: O(sections). Thread safety: builds and returns a new Body; reads base and sections only.
inline TurnedSolidBuild make_turned_solid(const cad::geom::Plane& base, double cu, double cv,
                                         std::span<const TurnSection> sections, double tol) {
  using cad::geom::Circle;
  using cad::geom::Cone;
  using cad::geom::Cylinder;
  using cad::geom::line_through;
  using cad::geom::Plane;
  using cad::geom::point_at;
  using cad::topo::at;
  using cad::topo::CoedgeId;

  if (!(std::isfinite(tol) && tol > 0.0)) {
    return TurnedSolidBuild{TurnedSolidError::bad_tolerance, 0, {}, {}};
  }
  if (!(std::isfinite(cu) && std::isfinite(cv))) {
    return TurnedSolidBuild{TurnedSolidError::bad_center, 0, {}, {}};
  }
  if (sections.empty()) {
    return TurnedSolidBuild{TurnedSolidError::no_sections, 0, {}, {}};
  }
  const std::uint32_t n = static_cast<std::uint32_t>(sections.size());
  // rs[i] the radius section i is built to start with, re[i] the radius it is built to end with,
  // cyl[i] whether it is a cylinder, shoulder[i] whether a shoulder follows it.
  std::vector<double> rs(static_cast<std::size_t>(n));
  std::vector<double> re(static_cast<std::size_t>(n));
  std::vector<char> cyl(static_cast<std::size_t>(n), 0);
  std::vector<char> shoulder(static_cast<std::size_t>(n), 0);
  for (std::uint32_t i = 0; i != n; ++i) {
    const TurnSection& s = sections[i];
    if (!(std::isfinite(s.r0) && s.r0 > tol && std::isfinite(s.r1) && s.r1 > tol)) {
      return TurnedSolidBuild{TurnedSolidError::bad_radius, i, {}, {}};
    }
    if (!(std::isfinite(s.length) && s.length > tol)) {
      return TurnedSolidBuild{TurnedSolidError::bad_length, i, {}, {}};
    }
    if (i == 0) {
      rs[0] = s.r0;
    } else {
      shoulder[i - 1] = (std::fabs(s.r0 - re[i - 1]) > tol) ? 1 : 0;
      rs[i] = shoulder[i - 1] ? s.r0 : re[i - 1];
    }
    cyl[i] = (std::fabs(s.r1 - rs[i]) > tol) ? 0 : 1;
    re[i] = cyl[i] ? rs[i] : s.r1;
    if (i != 0 && !shoulder[i - 1] && cyl[i - 1] && cyl[i]) {
      return TurnedSolidBuild{TurnedSolidError::same_radius, i, {}, {}};
    }
  }

  cad::topo::Body b;
  b.tol = tol;

  const auto rim = [&](double r, double z) {
    return point_at(base, cu + r, cv) + base.normal * z;
  };
  const auto axis_at = [&](double z) { return point_at(base, cu, cv) + base.normal * z; };
  const auto level_up = [&](double z) {
    return Plane{base.origin + base.normal * z, base.x_dir, base.y_dir, base.normal};
  };
  const auto level_down = [&](double z) {
    return Plane{base.origin + base.normal * z, base.x_dir, -base.y_dir, -base.normal};
  };
  const auto frame_up = [&](double z) {
    return Plane{axis_at(z), base.x_dir, base.y_dir, base.normal};
  };
  const auto frame_down = [&](double z) {
    return Plane{axis_at(z), base.x_dir, -base.y_dir, -base.normal};
  };
  const auto circle_up = [&](double r, double z) {
    return Circle{Plane{axis_at(z), base.x_dir, base.y_dir, base.normal}, r};
  };
  const auto circle_down = [&](double r, double z) {
    return Circle{Plane{axis_at(z), base.x_dir, -base.y_dir, -base.normal}, r};
  };
  const auto add_circle_edge = [&](auto edge, const Circle& c) {
    const cad::topo::CurveRef curve = add_curve(b, c);
    at(b, edge).curve = curve;
    at(b, edge).t0 = 0.0;
    at(b, edge).t1 = cad::geom::kTwoPi;
  };
  std::vector<TurnFace> faces;
  const auto record = [&](std::uint32_t f, TurnFaceKind kind, std::uint32_t section) {
    if (f >= faces.size()) {
      faces.resize(static_cast<std::size_t>(f) + 1);
    }
    faces[static_cast<std::size_t>(f)] = TurnFace{kind, section};
  };

  const cad::topo::MvfsResult m = cad::topo::mvfs(b, rim(rs[0], 0.0));
  const cad::topo::MefResult bottom = *cad::topo::mef(b, m.loop, CoedgeId{}, CoedgeId{});
  const cad::topo::SurfaceRef start = add_surface(b, level_down(0.0));
  at(b, bottom.face).surface = start;
  add_circle_edge(bottom.edge, circle_up(rs[0], 0.0));
  record(bottom.face.index, TurnFaceKind::start, 0);

  auto wall = m.face;
  auto wall_loop = m.loop;
  auto walk = bottom.n1;
  std::uint32_t wall_index = m.face.index;
  double z = 0.0;

  for (std::uint32_t i = 0; i != n; ++i) {
    const double ra = rs[i];
    const double rb = re[i];
    const double h = sections[i].length;
    const double ztop = z + h;
    const bool is_cyl = cyl[i] != 0;

    const cad::topo::MevResult seam = *cad::topo::mev(b, wall_loop, walk, rim(rb, ztop));
    const cad::geom::Line rail = *line_through(rim(ra, z), rim(rb, ztop), 0.0);
    const cad::topo::CurveRef rail_curve = add_curve(b, rail);
    at(b, seam.edge).curve = rail_curve;
    at(b, seam.edge).t0 = 0.0;
    at(b, seam.edge).t1 = is_cyl ? h : cad::math::length(rim(rb, ztop) - rim(ra, z));
    const cad::topo::MefResult top = *cad::topo::mef(b, wall_loop, seam.c1, seam.c1);
    add_circle_edge(top.edge, circle_down(rb, ztop));
    if (is_cyl) {
      const cad::topo::SurfaceRef wall_surf = add_surface(b, Cylinder{frame_up(z), ra});
      at(b, wall).surface = wall_surf;
    } else if (rb > ra) {
      const cad::topo::SurfaceRef wall_surf =
          add_surface(b, Cone{frame_up(z), ra, std::atan2(rb - ra, h)});
      at(b, wall).surface = wall_surf;
    } else {
      const cad::topo::SurfaceRef wall_surf =
          add_surface(b, Cone{frame_down(ztop), rb, std::atan2(ra - rb, h)});
      at(b, wall).surface = wall_surf;
    }
    record(wall_index, TurnFaceKind::wall, i);
    z = ztop;

    if (i + 1 == n) {
      const cad::topo::SurfaceRef end = add_surface(b, level_up(z));
      at(b, top.face).surface = end;
      record(top.face.index, TurnFaceKind::end, n - 1);
      break;
    }
    if (!shoulder[i]) {
      wall = top.face;
      wall_loop = top.loop;
      walk = top.n2;
      wall_index = top.face.index;
      continue;
    }

    const double rn = rs[i + 1];
    const cad::topo::MevResult rad = *cad::topo::mev(b, top.loop, top.n2, rim(rn, z));
    const cad::topo::MefResult ring = *cad::topo::mef(b, top.loop, rad.c1, rad.c1);
    add_circle_edge(ring.edge, circle_down(rn, z));
    const bool down = rn < rb;
    (void)cad::topo::kemr(b, down ? rad.c2 : rad.c1);
    const cad::topo::SurfaceRef shoulder_surf = add_surface(b, down ? level_up(z) : level_down(z));
    at(b, top.face).surface = shoulder_surf;
    record(top.face.index, TurnFaceKind::shoulder, i);
    wall = ring.face;
    wall_loop = ring.loop;
    walk = ring.n2;
    wall_index = ring.face.index;
  }

  TurnedSolidBuild out;
  out.body = std::move(b);
  out.faces = std::move(faces);
  return out;
}

}  // namespace cad::ops
