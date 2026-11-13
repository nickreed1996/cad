// plate.hpp — plates (a prism with through holes): check_plate_holes, the input checks for the holes of
// a plate (T-101), and make_plate, the operation that builds one (T-103).
//
// What a plate is here. The prism make_prism builds over a base polygon, with the material of a hole
// removed all the way through along the prism's height, one hole polygon per hole. A hole is given
// like the base: 3D points in the base plane, in order around the hole, anticlockwise about the same
// normal as the base. Each hole is one add_through_hole call and raises the shell's genus by one, so a
// plate's genus is its number of holes.
//
// What a valid hole is. At least 3 points, every coordinate finite; every edge (the closing edge
// included) longer than tol; an area (a fan normal longer than tol * tol); every point within tol of
// the base plane; a boundary that is a simple polygon once projected onto that plane; a turning
// direction that agrees with the base's about the base's normal. What a valid layout is is
// cad::math::check_holes' answer: every hole inside the base's boundary, no two boundaries with a
// common point, no hole inside another hole.
//
// Why the holes are checked against the base plane and projected with make_prism's frame. The plate is
// the prism over the base make_prism checked, whose plane is the one through base[0] along the base's
// fan normal and whose 2D coordinates are the ones its step 6b projects the base into. Using the same
// normal, the same plane and the same projection puts the base and the holes in one frame: how far off
// the plate's own plane a hole point is, is measured against the plane through base[0] that the prism
// gets, and check_holes is given the projected base and the projected holes — the same 2D coordinates
// make_prism tests the base in.
//
// Why the order of the checks is fixed, and why each hole is fully checked before the next (D-004). An
// input can break several rules at once, and a caller that only gets one reason must always get the
// same one. So for one hole the checks run in the order of the PlateHolesError enumerators, hole 0
// entirely before hole 1, and the layout of all holes is checked only after every hole passed its own
// checks — the way make_prism checks one base's rules in a fixed order.
//
// make_plate: both checks before anything is cut. make_prism's checks run first, then
// check_plate_holes', and a hole is cut only after both passed. A rejected input returns an empty Body
// and no cuts rather than a plate cut part-way, and it returns one reason: make_prism's error and
// crossing when the prism stage refused, otherwise check_plate_holes' result. An input that breaks both
// stages' rules reports the prism error — the order is fixed so the same input always gives the same
// reason (D-004).
//
// make_plate: why a hole is cut from the top face down to the bottom. add_through_hole wants the hole
// ring in the plane of the face it starts at, anticlockwise seen from the side that face's outward
// normal points to, and a depth carrying it onto the plane of the face it lands on. The hole points lie
// in the base plane, so adding height puts the ring in the plane of make_prism's top face (face 0),
// whose outward normal is the base's normal nhat — the side a valid hole turns anticlockwise about —
// and the depth -height carries it onto the bottom face (face 1). The same ring read on the bottom face
// would be clockwise about that face's outward normal -nhat, the sense add_through_hole refuses.
//
// make_plate: which entities a hole creates. One add_through_hole call per hole, and
// through_hole.hpp's "Which entity is which" says where each one lands: the hole's top vertices are
// first_top + k and its bottom vertices first_top + m + k, the side over hole edge Qk -> Q(k+1) is face
// first_side + k, and its two loops are top_loop and bottom_loop. PlateBuild::cuts[h] is that answer
// for hole h unchanged, so a caller can name a hole's entities by index. Each hole changes the counts by
// ΔV +2m, ΔE +3m, ΔF +m, ΔL +m+2 and ΔG +1.
//
// make_plate: why a side plane's normal is cross(d, -height). For a polygon that turns anticlockwise
// about nhat, prism.hpp gives the side over an edge with direction d the outward normal
// cross(d, height), pointing away from the polygon's interior. A hole turns the same way about the same
// normal, but its material is outside the hole, so there that normal points into the material; the face
// lining the hole points the other way — out of the material, into the hole — which is
// cross(d, -height). The sign of height's component along nhat decides which of the two is outward, and
// it is positive: make_prism's flat check refuses a component of tol or less.
//
// make_plate: why the dead bridge edge gets no line. add_through_hole's step 1 hangs the first hole
// point off an existing vertex of the top loop on a bridge edge and its step 4 (kemr) kills that edge
// again; the record keeps its slot so the indices of every entity after it still count it (D-009), and
// check_topology and check_geometry skip dead records (validate.hpp), so it gets no curve. Step 3c
// skips every edge it finds dead, the bridge included.
//
// make_plate: the order the planes and lines are added, and why it is fixed (D-004). make_prism's
// planes and lines come first; then for each hole in order, its m side planes in k order, then the
// lines of the edges that hole added in edge order. add_surface and add_curve append their records and
// a face or edge stores the index it was handed, so another order would build the same solid with
// different indices; this order gives the same input the same body record for record in every build.
//
// Why the precondition is not checked. make_prism(base, height, tol) succeeding for the plate's height
// implies everything step 1 needs: tol positive and finite, base at least 3 finite points, base fan
// normal longer than tol * tol, and base[1] - base[0] long enough for make_plane. make_plate calls
// make_prism first, so checking that here again would only report a second reason for what the caller
// already knows; step 1 dereferences the normal and the frame directly.
//
// Exactness. The 2D tests — cad::math::first_self_intersection and check_holes — are exact on the
// coordinates they are given (see cad/math/polygon_holes.hpp), but they are given projected
// coordinates and the projection rounds: a hole whose boundary only just meets or only just misses
// another within that rounding may be classified either way, as make_prism's step 6b says for the base.
//
// Cost of check_plate_holes: O(sum m) for the per-hole size, finiteness, edge, area and plane checks
// (m = a hole's point count), O(m^2) per hole for the simple-polygon check, plus check_holes for the
// layout. Allocates the projected points.
//
// Cost of make_plate: make_prism, then check_plate_holes, then O(m^2) per hole for add_through_hole's
// operators (through_hole.hpp). Allocates the projected points and, per hole, the ring of the hole on
// the top face.
//
// Thread safety: check_plate_holes reads its inputs only and keeps no state. make_plate writes only the
// Body it builds and returns, and reads its inputs. Both are safe to call concurrently on distinct
// inputs and on shared read-only ones.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <optional>, <utility>, <vector>, cad/geom/line.hpp,
// cad/geom/plane.hpp, cad/math/point2.hpp, cad/math/point3.hpp, cad/math/polygon2.hpp,
// cad/math/polygon_holes.hpp, cad/math/vec3.hpp, cad/ops/prism.hpp, cad/ops/through_hole.hpp and
// cad/topo/body.hpp.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/polygon2.hpp"
#include "cad/math/polygon_holes.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// Why check_plate_holes refused the holes. none when they are valid. The checks run in the order of
// the enumerators for each hole (see check_plate_holes); the last four are the layout of all holes.
enum class PlateHolesError : std::uint8_t {
  none,
  too_few_points,    // holes[hole].size() < 3
  not_finite,        // a coordinate of a point of the hole is not finite (NaN or infinite)
  degenerate,        // an edge of the hole (closing edge included) is not longer than tol, or the
                     // hole's fan normal is not longer than tol * tol (no area)
  not_planar,        // a point of the hole is more than tol from the base plane
  self_intersecting, // the hole, projected onto the base plane, is not a simple polygon
  clockwise,         // the hole does not turn anticlockwise about the base's normal
  meets_outer,       // check_holes: hole_meets_outer
  outside,           // check_holes: hole_outside
  holes_meet,        // check_holes: holes_meet (hole < other)
  hole_in_hole,      // check_holes: hole_in_hole (hole inside other)
};

// The result: the error and the indices it is about. hole is the hole's index in `holes` (0 on none);
// other is 0 except for holes_meet and hole_in_hole, where it is the second hole, as check_holes
// reports it.
struct PlateHolesCheck {
  PlateHolesError error = PlateHolesError::none;
  std::size_t hole = 0;
  std::size_t other = 0;
};

namespace detail {

// The fan normal of p: N = sum over k = 1 .. n-2 of cross(p[k] - p[0], p[k+1] - p[0]), accumulated in
// that order from N = {0, 0, 0} (exactly make_prism's step 5 formula, so the bits agree with it). |N|
// is twice the area of a planar polygon; N points to the side p turns anticlockwise about. n < 3
// gives {0, 0, 0}.
inline cad::math::Vec3 fan_normal(const std::vector<cad::math::Point3>& p) noexcept {
  cad::math::Vec3 N{0.0, 0.0, 0.0};
  for (std::size_t k = 1; k + 1 < p.size(); ++k)
    N = N + cad::math::cross(p[k] - p[0], p[k + 1] - p[0]);
  return N;
}

}  // namespace detail

// Whether holes can be cut through the plate over base with tolerance tol.
//
// Precondition (not checked): make_prism(base, height, tol) succeeds for the plate's height; so tol is
// positive and finite, base has at least 3 finite points, and its fan normal is longer than tol * tol.
// Steps, in this order:
//   1. nhat = *normalized(detail::fan_normal(base), tol * tol);
//      frame = *make_plane(base[0], nhat, base[1] - base[0], 0.0)   (make_prism's step 6b frame).
//   2. For h = 0 .. holes.size()-1, with q = holes[h] and m = q.size(), every check of hole h before
//      hole h+1, the first that fails returning {error, h, 0}:
//      a. m < 3: too_few_points.
//      b. any coordinate of any point of q not finite (written !(isfinite(x) && isfinite(y) &&
//         isfinite(z))): not_finite.
//      c. any k = 0 .. m-1 with !(distance(q[k], q[(k + 1) % m]) > tol): degenerate.
//      d. N = detail::fan_normal(q); !normalized(N, tol * tol): degenerate.
//      e. any point p of q (q[0] included) with !(fabs(dot(p - base[0], nhat)) <= tol): not_planar.
//      f. uv = the points of q projected with project(frame, p), as Point2{c[0], c[1]};
//         first_self_intersection(uv) has a value: self_intersecting.
//      g. !(dot(N, nhat) > 0.0): clockwise.
//   3. The layout: check_holes(base projected the same way, the uv of every hole in order); map its
//      error to meets_outer, outside, holes_meet, hole_in_hole with its hole and other unchanged, or
//      return {none, 0, 0}.
// Inclusive and strict as make_prism: an edge of exactly tol is degenerate, a point exactly tol from
// the plane is planar. Reads its inputs only. Allocates the projected points.
// Cost: O(sum m) for steps 2a to 2e, O(m^2) per hole for 2f, plus check_holes.
inline PlateHolesCheck check_plate_holes(const std::vector<cad::math::Point3>& base,
                                         const std::vector<std::vector<cad::math::Point3>>& holes,
                                         double tol) {
  // 1. The base's normal and frame: the same ones make_prism derives for this base.
  const std::optional<cad::math::Vec3> nhat =
      cad::math::normalized(detail::fan_normal(base), tol * tol);
  const cad::geom::Plane frame =
      *cad::geom::make_plane(base[0], *nhat, base[1] - base[0], 0.0);

  // The (u, v) of every point of q in that frame, appended to `out`, which starts empty.
  const auto project_into = [&frame](const std::vector<cad::math::Point3>& q,
                                     std::vector<cad::math::Point2>& out) {
    out.reserve(q.size());
    for (const cad::math::Point3& p : q) {
      const std::array<double, 2> c = cad::geom::project(frame, p);
      out.push_back(cad::math::Point2{c[0], c[1]});
    }
  };

  std::vector<cad::math::Point2> outer;
  project_into(base, outer);
  std::vector<std::vector<cad::math::Point2>> uvs;
  uvs.reserve(holes.size());

  // 2. Every check of one hole before the next hole starts.
  for (std::size_t h = 0; h < holes.size(); ++h) {
    const std::vector<cad::math::Point3>& q = holes[h];
    const std::size_t m = q.size();

    // a. A hole is a polygon.
    if (m < 3)
      return {PlateHolesError::too_few_points, h, 0};

    // b. Every coordinate finite, written with ! and isfinite so a NaN or an infinite coordinate fails.
    for (const cad::math::Point3& p : q)
      if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)))
        return {PlateHolesError::not_finite, h, 0};

    // c. Every edge longer than tol, the closing edge included (strict: exactly tol is refused).
    for (std::size_t k = 0; k < m; ++k)
      if (!(cad::math::distance(q[k], q[(k + 1) % m]) > tol))
        return {PlateHolesError::degenerate, h, 0};

    // d. An area to hang a hole on (normalized is inclusive, so |N| of exactly tol * tol is refused).
    const cad::math::Vec3 N = detail::fan_normal(q);
    if (!cad::math::normalized(N, tol * tol))
      return {PlateHolesError::degenerate, h, 0};

    // e. Every point within tol of the base plane through base[0] (inclusive).
    for (const cad::math::Point3& p : q)
      if (!(std::fabs(cad::math::dot(p - base[0], *nhat)) <= tol))
        return {PlateHolesError::not_planar, h, 0};

    // f. The hole must be a simple polygon in the base plane. Its uv is kept for the layout.
    uvs.emplace_back();
    std::vector<cad::math::Point2>& uv = uvs.back();
    project_into(q, uv);
    if (cad::math::first_self_intersection(uv))
      return {PlateHolesError::self_intersecting, h, 0};

    // g. nhat points to the side the base turns anticlockwise about, so the hole must too.
    if (!(cad::math::dot(N, *nhat) > 0.0))
      return {PlateHolesError::clockwise, h, 0};
  }

  // 3. The layout of all holes against the base and against each other, in the same frame.
  const cad::math::HolesCheck layout = cad::math::check_holes(outer, uvs);
  PlateHolesError error = PlateHolesError::none;
  switch (layout.error) {
    case cad::math::HolesError::none:
      error = PlateHolesError::none;
      break;
    case cad::math::HolesError::hole_meets_outer:
      error = PlateHolesError::meets_outer;
      break;
    case cad::math::HolesError::hole_outside:
      error = PlateHolesError::outside;
      break;
    case cad::math::HolesError::holes_meet:
      error = PlateHolesError::holes_meet;
      break;
    case cad::math::HolesError::hole_in_hole:
      error = PlateHolesError::hole_in_hole;
      break;
  }
  return {error, layout.hole, layout.other};
}

// Which stage refused make_plate's input. none on success.
enum class PlateError : std::uint8_t {
  none,
  prism,  // make_prism(base, height, tol) failed: see PlateBuild::prism and crossing
  holes,  // check_plate_holes(base, holes, tol) failed: see PlateBuild::holes
};

// The result of make_plate. On success error == none, body is the plate and cuts[h] is what
// add_through_hole returned for hole h. On failure body is an empty Body and cuts is empty, and:
// for prism, prism and crossing are make_prism's error and crossing (holes left default); for holes,
// holes is check_plate_holes' result (prism none, crossing {0, 0}).
struct PlateBuild {
  PlateError error = PlateError::none;
  PrismError prism = PrismError::none;
  cad::math::EdgePair crossing{};
  PlateHolesCheck holes{};
  cad::topo::Body body;
  std::vector<ThroughHole> cuts;
};

// The plate over base swept by height, with every hole of holes cut through it, tolerance tol.
//
// Inputs: base in order around the polygon (P0 .. P(n-1)), the holes given like base — points in the
// base plane, each hole anticlockwise like the base (check_plate_holes says exactly what is accepted),
// the height vector and tol > 0. On success body is make_prism's prism with each hole cut through it
// and with one plane per face and one line per live edge, and cuts[h] is the entity map of hole h
// (through_hole.hpp: its top vertices, bottom vertices, side faces and loops). On failure error names
// the stage that refused the input and body is empty.
//
// Steps, in this order:
//   1. pb = make_prism(base, height, tol); on error return {prism, pb.error, pb.crossing}.
//   2. hc = check_plate_holes(base, holes, tol); on error return {holes, hc}.
//   3. b = pb.body (moved). For h = 0 .. holes.size()-1, with q = holes[h], m = q.size():
//      a. top[k] = q[k] + height for k = 0 .. m-1 (the hole on the top face, face 0);
//         e_first = b.edges.size();
//         th = *add_through_hole(b, FaceId{0}, FaceId{1}, top, -height)   (into the bottom, face 1).
//      b. For k = 0 .. m-1, in order: d = top[(k + 1) % m] - top[k];
//         plane = *make_plane(top[k], cross(d, -height), d, 0.0); add it with add_surface and store
//         the reference in the surface of face th.first_side.index + k. (The side over Qk -> Q(k+1);
//         cross(d, -height) points into the hole, out of the material, because the hole turns
//         anticlockwise about the base normal and height has a positive component along it.)
//      c. For every edge i = e_first .. b.edges.size()-1, in order, that is alive (the bridge edge
//         add_through_hole made first is dead; skip it): a = point of v0, z = point of v1;
//         curve = add_curve(b, *line_through(a, z, 0.0)), t0 = 0.0, t1 = length(z - a), exactly as
//         make_prism's step 10.
//      d. Append th to cuts.
//   4. Return {none, body = b, cuts}.
//
// So the planes and lines of the prism come first (make_prism's), then for each hole in order its m
// side planes, then its new edges' lines: the same input gives the same body record for record, in
// every build (D-004). Not noexcept: the body's vectors may allocate.
//
// Cost: make_prism, check_plate_holes, then O(m²) per hole for the operators.
inline PlateBuild make_plate(const std::vector<cad::math::Point3>& base,
                             const std::vector<std::vector<cad::math::Point3>>& holes,
                             cad::math::Vec3 height, double tol) {
  // 1. The prism, whose checks come first; its error and crossing are reported as they are.
  PrismBuild pb = make_prism(base, height, tol);
  if (pb.error != PrismError::none)
    return {PlateError::prism, pb.error, pb.crossing, PlateHolesCheck{}, cad::topo::Body{}, {}};

  // 2. The holes, checked against the base before anything is cut.
  const PlateHolesCheck hc = check_plate_holes(base, holes, tol);
  if (hc.error != PlateHolesError::none)
    return {PlateError::holes, PrismError::none, cad::math::EdgePair{}, hc, cad::topo::Body{}, {}};

  // 3. One hole at a time, all of its geometry before the next hole starts.
  cad::topo::Body b = std::move(pb.body);
  std::vector<ThroughHole> cuts;
  cuts.reserve(holes.size());
  for (std::size_t h = 0; h < holes.size(); ++h) {
    const std::vector<cad::math::Point3>& q = holes[h];
    const std::size_t m = q.size();

    // a. The hole ring on the top face, and the hole's topology down into the bottom face.
    std::vector<cad::math::Point3> top;
    top.reserve(m);
    for (const cad::math::Point3& p : q)
      top.push_back(p + height);
    const std::size_t e_first = b.edges.size();
    const ThroughHole th =
        *add_through_hole(b, cad::topo::FaceId{0}, cad::topo::FaceId{1}, top, -height);

    // b. The m side planes, in hole order: the side over Qk -> Q(k+1) is face first_side + k
    // (through_hole.hpp), and its normal cross(d, -height) points into the hole, out of the material.
    for (std::size_t k = 0; k < m; ++k) {
      const cad::math::Vec3 d = top[(k + 1) % m] - top[k];
      const cad::geom::Plane plane =
          *cad::geom::make_plane(top[k], cad::math::cross(d, -height), d, 0.0);
      const cad::topo::SurfaceRef ref = cad::topo::add_surface(b, plane);
      b.faces[th.first_side.index + k].surface = ref;
    }

    // c. A line for every edge the hole added, in edge order. The bridge edge is dead: it is not part
    // of the solid, so it gets no curve.
    for (std::size_t i = e_first; i < b.edges.size(); ++i) {
      cad::topo::Edge& e = b.edges[i];
      if (!e.alive)
        continue;
      const cad::math::Point3 a = cad::topo::at(b, e.v0).point;
      const cad::math::Point3 z = cad::topo::at(b, e.v1).point;
      const cad::topo::CurveRef ref = cad::topo::add_curve(b, *cad::geom::line_through(a, z, 0.0));
      e.curve = ref;
      e.t0 = 0.0;
      e.t1 = cad::math::length(z - a);
    }

    // d. The hole's entity map, in hole order.
    cuts.push_back(th);
  }

  // 4. Done.
  return {PlateError::none, PrismError::none, cad::math::EdgePair{}, PlateHolesCheck{},
          std::move(b), std::move(cuts)};
}

}  // namespace cad::ops
