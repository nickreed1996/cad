// bounds.hpp — the tight axis-aligned box (Box3, T-051) of each bounded curve and surface: a
// segment of a line, a circle, an ellipse, a sphere, a torus.
//
// What it is for. Topology (M3) stores a box on every edge and face and rejects pairs whose boxes do
// not overlap before paying for the exact geometry (see "cad/math/box3.hpp"). These are the boxes of
// the shapes a part is built from.
//
// Exact and tight. For a right-handed orthonormal frame (what make_plane returns) each function here
// returns the smallest axis-aligned box holding the whole shape, computed in closed form, so every
// face touches the shape. Frames are used as given and are never re-normalized; the sentence above
// is about orthonormal frames.
//
// Doubles. The formulas are exact in real arithmetic. In doubles each bound is rounded, so a box is
// not guaranteed to hold the shape: a caller that needs containment pads it first with
// cad::math::padded(b, tol).
//
// Where the circle formula comes from. A circle's point at parameter t is
// c + r (x_dir cos t + y_dir sin t), so along axis i (x, y or z) its coordinate is
// c_i + r (x_i cos t + y_i sin t). The maximum over t of a cos t + b sin t is sqrt(a^2 + b^2), the
// amplitude of that sinusoid, and its minimum is the negation, so the coordinate ranges over
// c_i +/- r sqrt(x_i^2 + y_i^2). The ellipse is the same with a = major * x_i and b = minor * y_i.
// The torus is the circle of radius major swept by a sphere of radius minor: its tube's centre circle
// has half-extent major * sqrt(x_i^2 + y_i^2) along axis i and the tube adds minor in every direction.
//
// A frame from make_plane is orthonormal, so x_i^2 + y_i^2 = 1 - n_i^2 and a circle in the XY plane
// has half-extent r in x and y and 0 in z. That identity is not used in the code, where it loses
// digits when n_i is near 1.
//
// NaN. In box(Circle), box(Ellipse), box(Sphere) and box(Torus) a NaN radius or frame component
// propagates through *, std::sqrt and + - into the bounds of every axis it reaches; box3.hpp
// documents what a box with a NaN bound does. segment_box is different, because Box3's expanded
// ignores a NaN coordinate of the point it adds: a NaN that reaches the point at t0 (a NaN t0, or a
// NaN in l) gives NaN bounds on that axis, but a NaN that reaches only the point at t1 (a NaN t1)
// leaves that axis with the t0 point's finite bounds.
//
// Reproducibility. Only + - * and std::sqrt are used — exact or correctly rounded — so the same
// inputs give bit-identical bounds in every build and at any thread count (docs/decisions/D-004).
// No error bounds are proven here.
//
// Only <cmath> and the project headers included below.
#pragma once

#include <cmath>

#include "cad/geom/circle.hpp"
#include "cad/geom/ellipse.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/sphere.hpp"
#include "cad/geom/torus.hpp"
#include "cad/math/box3.hpp"

namespace cad::geom {

// The box of the segment of l between parameters t0 and t1:
// expanded(point_box(point_at(l, t0)), point_at(l, t1)), the smallest box holding both endpoints, and
// with them every point of the segment between. t0 and t1 are line parameters — for a line from
// make_line, signed distances from l.origin along l.dir — and may be given in either order; the two
// orders give the same box. t0 == t1 gives the box of that one point, flat on every axis.
inline cad::math::Box3 segment_box(const Line& l, double t0, double t1) noexcept {
  return cad::math::expanded(cad::math::point_box(point_at(l, t0)), point_at(l, t1));
}

// The box of the whole circle: per axis i, with x_i = c.frame.x_dir.i, y_i = c.frame.y_dir.i and
// c_i = c.frame.origin.i, the half-extent is e_i = c.radius * std::sqrt(x_i * x_i + y_i * y_i) and
// lo_i = c_i - e_i, hi_i = c_i + e_i. c.frame is used as given; c.radius is a length in the frame's
// units. A circle in the XY plane is flat in z: its x_dir.z and y_dir.z are 0.
inline cad::math::Box3 box(const Circle& c) noexcept {
  const cad::math::Point3& o = c.frame.origin;
  const cad::math::Vec3& x = c.frame.x_dir;
  const cad::math::Vec3& y = c.frame.y_dir;
  const double ex = c.radius * std::sqrt(x.x * x.x + y.x * y.x);
  const double ey = c.radius * std::sqrt(x.y * x.y + y.y * y.y);
  const double ez = c.radius * std::sqrt(x.z * x.z + y.z * y.z);
  return {cad::math::Point3{o.x - ex, o.y - ey, o.z - ez},
          cad::math::Point3{o.x + ex, o.y + ey, o.z + ez}};
}

// The box of the whole ellipse: per axis i, with A = e.major * x_i, B = e.minor * y_i (x_i and y_i
// the frame directions as in box(const Circle&)) and c_i = e.frame.origin.i, the half-extent is
// std::sqrt(A * A + B * B) and lo_i = c_i - that, hi_i = c_i + that. e.frame is used as given and the
// semi-axes are lengths in the frame's units; the box does not depend on which of the two is larger.
inline cad::math::Box3 box(const Ellipse& e) noexcept {
  const cad::math::Point3& o = e.frame.origin;
  const cad::math::Vec3& x = e.frame.x_dir;
  const cad::math::Vec3& y = e.frame.y_dir;
  const double ax = e.major * x.x, bx = e.minor * y.x;
  const double ay = e.major * x.y, by = e.minor * y.y;
  const double az = e.major * x.z, bz = e.minor * y.z;
  const double ex = std::sqrt(ax * ax + bx * bx);
  const double ey = std::sqrt(ay * ay + by * by);
  const double ez = std::sqrt(az * az + bz * bz);
  return {cad::math::Point3{o.x - ex, o.y - ey, o.z - ez},
          cad::math::Point3{o.x + ex, o.y + ey, o.z + ez}};
}

// The box of the whole sphere: lo_i = c_i - s.radius and hi_i = c_i + s.radius, with
// c_i = s.frame.origin.i. Only the centre is used; a sphere is the same in every direction, so the
// box is a cube and s.frame's directions do not enter it.
inline cad::math::Box3 box(const Sphere& s) noexcept {
  const cad::math::Point3& o = s.frame.origin;
  const double r = s.radius;
  return {cad::math::Point3{o.x - r, o.y - r, o.z - r},
          cad::math::Point3{o.x + r, o.y + r, o.z + r}};
}

// The box of the whole torus: per axis i, with x_i = t.frame.x_dir.i, y_i = t.frame.y_dir.i and
// c_i = t.frame.origin.i, the half-extent is e_i = t.major * std::sqrt(x_i * x_i + y_i * y_i) +
// t.minor and lo_i = c_i - e_i, hi_i = c_i + e_i. The tube's centre circle — a circle of radius
// major — has half-extent major * sqrt(x_i^2 + y_i^2) along axis i; the tube of radius minor adds
// minor in every direction. t.frame is used as given and both radii are lengths in its units.
inline cad::math::Box3 box(const Torus& t) noexcept {
  const cad::math::Point3& o = t.frame.origin;
  const cad::math::Vec3& x = t.frame.x_dir;
  const cad::math::Vec3& y = t.frame.y_dir;
  const double ex = t.major * std::sqrt(x.x * x.x + y.x * y.x) + t.minor;
  const double ey = t.major * std::sqrt(x.y * x.y + y.y * y.y) + t.minor;
  const double ez = t.major * std::sqrt(x.z * x.z + y.z * y.z) + t.minor;
  return {cad::math::Point3{o.x - ex, o.y - ey, o.z - ez},
          cad::math::Point3{o.x + ex, o.y + ey, o.z + ez}};
}

}  // namespace cad::geom
