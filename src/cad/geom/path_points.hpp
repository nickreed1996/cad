// path_points: the places of a row of instances spaced equally by length along a path of lines and
// arcs (D-057 point 3: `pattern along_curve`).
//
// The edges follow outline_ring's convention: with n = e.size(), edge k runs from a_k = e[k].start to
// b_k = e[k + 1].start, and the last edge runs back to e[0].start when `closed` and to `end` when
// open (`end` is not read when closed). An arc turns about its center, anticlockwise when ccw. Unlike
// a profile, a path need not close on itself and may cross itself: the checks are only outline_ring's
// own per-edge ones (degenerate, bad_arc) with the same tol rule, because the same edges come from the
// same sketch reader, and nothing tests crossing since where the holes land is the hole op's affair.
//
// Spacing rule: instance i + 1 sits at length s along the path from the start, for i = 0 .. count - 1.
// Equal *length*, not equal parameter, so a row of holes is evenly spaced whatever the elements are:
// equal parameter would bunch instances on short elements. An open path puts the first instance at
// e[0].start and the last at `end` and divides by count - 1, so there are count - 1 equal gaps and the
// row spans the whole path; a closed loop divides by count, leaving count equal gaps, the last one
// running from the last instance back to the first. The two ends of an open path are the stored
// points, not recomputed from a length, so a hole at a chain's end lands exactly on the sketch's
// point.
//
// Formulas are fixed (D-004): dist(p, q) = sqrt(dx * dx + dy * dy) with dx = p.x - q.x and
// dy = p.y - q.y; an arc's sweep is measured with std::atan2 of its two ends exactly as outline_ring
// measures it (D-056), giving a sweep in (0, 2 pi] in the arc's own direction; the cumulative lengths
// add in edge order; s = L * double(i) / double(count or count - 1) multiplies before dividing; a
// line interpolates as a + (b - a) * f and an arc as c + r * (cos ang, sin ang) with
// ang = t0 + sweep * f. A path of lines only is bit-identical in every build, being built from
// + - * / and std::sqrt; a path with an arc takes its length from std::atan2 and its arc points
// from std::cos and std::sin, so its length and points agree only within a tolerance (D-004).
//
// Cost: O(n) for the checks and lengths, O(count * n) for the places. Pure, holds no state and is
// safe to call from several threads at once. Decisions: D-057, D-056, D-004.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/geom/outline_ring.hpp"
#include "cad/math/point2.hpp"

namespace cad::geom {

// Why the call failed. `none` on success; the first failure in the documented order of steps wins, and
// only that one is reported.
enum class PathError : std::uint8_t {
  none,
  bad_tolerance,  // tol is not finite and > 0
  empty,          // no edges
  bad_count,      // count < 2
  bad_point,      // a coordinate that is read is not finite
  degenerate,     // an edge whose two ends are no further apart than tol
  bad_arc,        // an arc whose radius is not > tol, or whose ends are not at one radius within tol
};

// The result: on success error none, `points` holds the `count` places in instance order and `length`
// the path's length L; on failure error set, `points` empty and `length` 0.
struct PathPoints {
  PathError error = PathError::none;
  std::vector<cad::math::Point2> points;  // count places in instance order; empty on error
  double length = 0.0;                    // the path's length L; 0 on error
};

// The places of `count` instances spaced equally by length along the path of lines and arcs `e`.
// Inputs: `e` the edges, in path order, with the last edge running to e[0].start when `closed` and to
// `end` when open; `end` is read only when open; `tol` the length tolerance used by every check and
// comparison here, and must be finite and > 0; `count` at least 2. Returns a PathPoints whose error
// reports the first step that failed, in this order:
// 1. bad_tolerance unless std::isfinite(tol) && tol > 0.0.
// 2. empty when e is empty.
// 3. bad_count when count < 2.
// 4. bad_point when a coordinate that is read is not finite: every e[k].start, every arc's
//    e[k].center, and `end` when open.
// 5. For each edge in order: degenerate when its two ends are no further apart than tol; for an arc,
//    bad_arc when its radius (the start's distance from the center) is not > tol, or when its two ends
//    are not within tol of one radius. The length of a line is dist(a, b); of an arc, r times the
//    sweep in (0, 2 pi] obtained from std::atan2 of the two ends, anticlockwise when e[k].ccw and
//    clockwise otherwise (D-056).
// 6. The cumulative lengths, added in edge order, and L = the last of them.
// 7. The places: instance 1 at e[0].start, and for an open path the last instance at `end`, both the
//    stored points; any other instance at length s along the path, where s divides L by count - 1 when
//    open and by count when closed. The edge holding s is the first whose cumulative length reaches s
//    (the last edge if none does), and the place is found by interpolating within it: a line linearly
//    in its two ends, an arc in the angle about its center. Cost O(n + count * n). Pure, and safe to
//    call from several threads at once.
inline PathPoints path_points(std::span<const OutlineEdge> e, cad::math::Point2 end, bool closed,
                              std::uint32_t count, double tol) {
  PathPoints out;
  if (!(std::isfinite(tol) && tol > 0.0)) {
    out.error = PathError::bad_tolerance;
    return out;
  }
  const std::size_t n = e.size();
  if (n == 0) {
    out.error = PathError::empty;
    return out;
  }
  if (count < 2U) {
    out.error = PathError::bad_count;
    return out;
  }
  auto finite_pt = [](cad::math::Point2 p) { return std::isfinite(p.x) && std::isfinite(p.y); };
  for (std::size_t k = 0; k < n; ++k) {
    if (!finite_pt(e[k].start) || (e[k].arc && !finite_pt(e[k].center))) {
      out.error = PathError::bad_point;
      return out;
    }
  }
  if (!closed && !finite_pt(end)) {
    out.error = PathError::bad_point;
    return out;
  }

  auto dist = [](cad::math::Point2 p, cad::math::Point2 q) {
    const double dx = p.x - q.x;
    const double dy = p.y - q.y;
    return std::sqrt(dx * dx + dy * dy);
  };
  auto start_of = [&](std::size_t k) { return e[k].start; };
  auto end_of = [&](std::size_t k) {
    if (k + 1 < n) return e[k + 1].start;
    return closed ? e[0].start : end;
  };

  std::vector<double> len(n, 0.0);
  std::vector<double> radius(n, 0.0);
  std::vector<double> t0(n, 0.0);
  std::vector<double> sweep(n, 0.0);
  for (std::size_t k = 0; k < n; ++k) {
    const cad::math::Point2 a = start_of(k);
    const cad::math::Point2 b = end_of(k);
    const double d = dist(a, b);
    if (!(d > tol)) {
      out.error = PathError::degenerate;
      return out;
    }
    if (!e[k].arc) {
      len[k] = d;
      continue;
    }
    const cad::math::Point2 c = e[k].center;
    const double r = dist(a, c);
    const double r1 = dist(b, c);
    if (!(r > tol) || !(std::fabs(r - r1) <= tol)) {
      out.error = PathError::bad_arc;
      return out;
    }
    const double ta = std::atan2(b.y - c.y, b.x - c.x);
    t0[k] = std::atan2(a.y - c.y, a.x - c.x);
    double dd = e[k].ccw ? ta - t0[k] : t0[k] - ta;
    if (dd <= 0.0) dd += kTwoPi;
    sweep[k] = e[k].ccw ? dd : -dd;
    radius[k] = r;
    len[k] = r * dd;
  }

  std::vector<double> cum(n + 1, 0.0);
  for (std::size_t k = 0; k < n; ++k) cum[k + 1] = cum[k] + len[k];
  const double L = cum[n];

  out.points.reserve(static_cast<std::size_t>(count));
  const double divisor = closed ? static_cast<double>(count) : static_cast<double>(count - 1U);
  for (std::uint32_t i = 0; i < count; ++i) {
    if (i == 0U) {
      out.points.push_back(e[0].start);
      continue;
    }
    if (!closed && i + 1U == count) {
      out.points.push_back(end);
      continue;
    }
    const double s = L * static_cast<double>(i) / divisor;
    std::size_t j = n - 1U;
    for (std::size_t k = 0; k < n; ++k) {
      if (cum[k + 1] >= s) {
        j = k;
        break;
      }
    }
    const double f = (s - cum[j]) / len[j];
    const cad::math::Point2 a = start_of(j);
    const cad::math::Point2 b = end_of(j);
    if (!e[j].arc) {
      out.points.push_back({a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f});
      continue;
    }
    const cad::math::Point2 c = e[j].center;
    const double ang = t0[j] + sweep[j] * f;
    out.points.push_back({c.x + radius[j] * std::cos(ang), c.y + radius[j] * std::sin(ang)});
  }
  out.length = L;
  return out;
}

}  // namespace cad::geom
