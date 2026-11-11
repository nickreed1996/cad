// geometry.hpp — the one place that turns a B-rep geometry reference into the geometry it names
// (T-058).
//
// Why this exists. A face stores a SurfaceRef and an edge stores a CurveRef, each {kind, index
// within that kind's array}, and the surfaces and curves themselves live once per Body in
// Body::planes, cylinders, cones, spheres, tori, lines, circles and ellipses
// (docs/decisions/D-009, cad/topo/body.hpp). So every piece of code that needs the geometry of a
// face or an edge needs the same switch from kind to array and element. It is written here once:
// a switch on r.kind with one case per enumerator and no `default:`, so the compiler warns when a
// kind is added to the enum and not handled here, and no virtual call or type-erased base is
// involved (docs/decisions/D-002). The validity checker's geometric checks are its first users.
//
// A reference whose kind is none has no geometry, and the functions below return nan in that case:
// Point3{nan, nan, nan} for a curve point, Vec3{nan, nan, nan} for a curve derivative and nan for
// a distance, where nan is std::numeric_limits<double>::quiet_NaN(). A caller that has to accept a
// face or edge with no geometry assigned yet can then run its comparison on the result unchanged:
// a NaN compares false against everything, so a check written as `!(d <= tol)` counts it as a
// failure and reports the entity, rather than passing it. in_range is the way to test the kind
// before calling, when the caller would rather branch than propagate.
//
// What a result is. Each function returns exactly what the cad::geom function it calls returns for
// that array element and argument — no scaling, reordering or rounding is added here — so the
// reproducibility of a result is that function's (D-004): the curve point and derivative of a
// circle or ellipse, and the signed distance of a cone, use std::sin and std::cos and therefore
// agree across builds only within a tolerance; a line's point and derivative and a plane's,
// cylinder's, sphere's or torus's signed distance use only + - * /, std::fabs and std::sqrt, so
// they are bit-identical in every build. The sign of a distance, and what each parameter means,
// are in the header for that kind: cad/geom/plane.hpp, cad/geom/cylinder.hpp, cad/geom/cone.hpp,
// cad/geom/sphere.hpp, cad/geom/torus.hpp, cad/geom/line.hpp, cad/geom/circle.hpp and
// cad/geom/ellipse.hpp.
//
// Precondition. For every function other than in_range, r.kind is none or in_range(b, r) holds;
// an out-of-range index is not checked, and indexing past the end of an array is undefined.
//
// Thread safety: these functions only read. Concurrent calls on the same const Body are safe.
//
// Only <cmath> and <limits>, cad/topo/body.hpp, the geom headers of the surface and curve kinds
// and cad/math/point3.hpp and cad/math/vec3.hpp.
#pragma once

#include <cmath>
#include <limits>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/ellipse.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/sphere.hpp"
#include "cad/geom/torus.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::topo {

// True when r names a slot this body has: r.kind is not none and r.index is below the size of that
// kind's array. Says nothing about the geometry itself — an empty array never is in range, and a
// reference into an array of another kind is not in range either.
inline bool in_range(const Body& b, CurveRef r) noexcept {
  switch (r.kind) {
    case CurveKind::none:
      return false;
    case CurveKind::line:
      return r.index < b.lines.size();
    case CurveKind::circle:
      return r.index < b.circles.size();
    case CurveKind::ellipse:
      return r.index < b.ellipses.size();
  }
  return false;
}

// True when r names a slot this body has: r.kind is not none and r.index is below the size of that
// kind's array. Says nothing about the geometry itself.
inline bool in_range(const Body& b, SurfaceRef r) noexcept {
  switch (r.kind) {
    case SurfaceKind::none:
      return false;
    case SurfaceKind::plane:
      return r.index < b.planes.size();
    case SurfaceKind::cylinder:
      return r.index < b.cylinders.size();
    case SurfaceKind::cone:
      return r.index < b.cones.size();
    case SurfaceKind::sphere:
      return r.index < b.spheres.size();
    case SurfaceKind::torus:
      return r.index < b.tori.size();
  }
  return false;
}

// The point of curve r at parameter t, in the body's length unit: cad::geom::point_at of the array
// element r names, with t the curve's own parameter (an angle for a circle or ellipse). kind none
// gives Point3{nan, nan, nan}. Precondition: kind none or in_range(b, r).
inline cad::math::Point3 curve_point(const Body& b, CurveRef r, double t) noexcept {
  switch (r.kind) {
    case CurveKind::none:
      break;
    case CurveKind::line:
      return cad::geom::point_at(b.lines[r.index], t);
    case CurveKind::circle:
      return cad::geom::point_at(b.circles[r.index], t);
    case CurveKind::ellipse:
      return cad::geom::point_at(b.ellipses[r.index], t);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  return {nan, nan, nan};
}

// The derivative of curve r with respect to its parameter t, in the body's length unit per unit of
// t: cad::geom::derivative of the array element r names. A line's derivative does not depend on t,
// so t is ignored for it. kind none gives Vec3{nan, nan, nan}. Precondition: kind none or
// in_range(b, r).
inline cad::math::Vec3 curve_derivative(const Body& b, CurveRef r, double t) noexcept {
  switch (r.kind) {
    case CurveKind::none:
      break;
    case CurveKind::line:
      return cad::geom::derivative(b.lines[r.index]);
    case CurveKind::circle:
      return cad::geom::derivative(b.circles[r.index], t);
    case CurveKind::ellipse:
      return cad::geom::derivative(b.ellipses[r.index], t);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  return {nan, nan, nan};
}

// The signed distance from surface r to q, in the body's length unit: cad::geom::signed_distance of
// the array element r names. Which side is positive is that kind's convention — see the geom header
// it dispatches to. kind none gives nan. Precondition: kind none or in_range(b, r).
inline double surface_signed_distance(const Body& b, SurfaceRef r, cad::math::Point3 q) noexcept {
  switch (r.kind) {
    case SurfaceKind::none:
      break;
    case SurfaceKind::plane:
      return cad::geom::signed_distance(b.planes[r.index], q);
    case SurfaceKind::cylinder:
      return cad::geom::signed_distance(b.cylinders[r.index], q);
    case SurfaceKind::cone:
      return cad::geom::signed_distance(b.cones[r.index], q);
    case SurfaceKind::sphere:
      return cad::geom::signed_distance(b.spheres[r.index], q);
    case SurfaceKind::torus:
      return cad::geom::signed_distance(b.tori[r.index], q);
  }
  return std::numeric_limits<double>::quiet_NaN();
}

// The unsigned distance from surface r to q, in the body's length unit: the absolute value of
// surface_signed_distance(b, r, q), so it carries no side information. kind none gives nan —
// std::fabs of nan is nan. Precondition: kind none or in_range(b, r).
inline double surface_distance(const Body& b, SurfaceRef r, cad::math::Point3 q) noexcept {
  return std::fabs(surface_signed_distance(b, r, q));
}

}  // namespace cad::topo
