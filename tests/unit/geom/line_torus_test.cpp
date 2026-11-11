// line_torus_test.cpp — acceptance tests for T-064: intersect(Line, Torus) in
// cad/geom/line_torus.hpp.
//
// - axis-aligned cases with known hits (4, 2 and 0 crossings, the hole);
// - random tori and lines through a known torus point, crossing at a clear angle: that point is one
//   of the hits, every hit lies on the torus, and every sign change of the signed distance along
//   the line is a hit;
// - far origins and non-unit directions give the same points;
// - zero or NaN direction, NaN or infinite origin: count 0;
// - a pinned result (bit-identical in every build).
#include "cad/geom/line_torus.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Line;
using cad::geom::LineTorusHits;
using cad::geom::Plane;
using cad::geom::Torus;
using cad::math::Point3;
using cad::math::Vec3;
namespace g = cad::geom;
namespace m = cad::math;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

constexpr double kPi = std::numbers::pi;

// R = 5, r = 2 on the default frame (centre at the origin, axis +Z).
const Torus kT{Plane{}, 5.0, 2.0};

void check_hits(const LineTorusHits& h, int n, const double* want, double tol) {
  CAD_CHECK(h.count == n);
  if (h.count != n) return;
  for (int i = 0; i < n; ++i) CAD_CHECK_NEAR(h.t[static_cast<std::size_t>(i)], want[i], tol);
  for (int i = n; i < 4; ++i) CAD_CHECK_EXACT(h.t[static_cast<std::size_t>(i)], 0.0);
}

}  // namespace

static_assert(noexcept(g::intersect(Line{}, Torus{})));

CAD_TEST(axis_aligned) {
  {
    // Along X through the centre: in at -7, out at -3, in at 3, out at 7.
    const double w[4] = {-7.0, -3.0, 3.0, 7.0};
    check_hits(g::intersect(Line{Point3{0, 0, 0}, Vec3{1, 0, 0}}, kT), 4, w, 1e-12);
  }
  {
    // The same line starting far away, with a direction of length 3: t in units of 3.
    const double w[4] = {(1000.0 - 7.0) / 3.0, (1000.0 - 3.0) / 3.0, (1000.0 + 3.0) / 3.0, (1000.0 + 7.0) / 3.0};
    check_hits(g::intersect(Line{Point3{-1000, 0, 0}, Vec3{3, 0, 0}}, kT), 4, w, 1e-10);
  }
  {
    // Vertical through the tube's centre circle at x = 5: z = -2 and 2.
    const double w[2] = {-2.0, 2.0};
    check_hits(g::intersect(Line{Point3{5, 0, 0}, Vec3{0, 0, 1}}, kT), 2, w, 1e-12);
  }
  // Along the axis: through the hole, no hits.
  check_hits(g::intersect(Line{Point3{0, 0, -10}, Vec3{0, 0, 1}}, kT), 0, nullptr, 0.0);
  // Above the torus: no hits.
  check_hits(g::intersect(Line{Point3{0, 0, 3}, Vec3{1, 0, 0}}, kT), 0, nullptr, 0.0);
  {
    // Along X at height z = 1: the tube's cross-section there has half-width sqrt(4 - 1).
    const double hw = std::sqrt(3.0);
    const double w[4] = {-5.0 - hw, -5.0 + hw, 5.0 - hw, 5.0 + hw};
    check_hits(g::intersect(Line{Point3{0, 0, 1}, Vec3{1, 0, 0}}, kT), 4, w, 1e-12);
  }
  {
    // Along Y at x = 6 (through the outer half of the tube only): y^2 = (5 + sqrt(4 - 1))^2 - 36 or
    // (5 - ...)^2 - 36 < 0; the line meets the tube where rho = sqrt(36 + y^2) is within 2 of 5.
    const double y1 = std::sqrt(49.0 - 36.0);  // rho = 7
    const LineTorusHits h = g::intersect(Line{Point3{6, 0, 0}, Vec3{0, 1, 0}}, kT);
    const double w[2] = {-y1, y1};
    check_hits(h, 2, w, 1e-12);
  }
}

CAD_TEST(random_crossings) {
  Lcg rng{64};
  int bad = 0;
  int tried = 0;
  for (int i = 0; i < 400; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 3.0;
    const double big = r + 0.5 + (rng.uniform() + 1.0) * 10.0;
    const Torus tor{*pl, big, r};
    const double u = rng.uniform() * kPi;
    const double v = rng.uniform() * kPi;
    const Point3 q = g::point_at(tor, u, v);
    const Vec3 nq = g::normal_at(tor, u, v);
    Vec3 d{rng.uniform(), rng.uniform(), rng.uniform()};
    const double len = std::sqrt(m::dot(d, d));
    if (!(len > 0.1)) continue;
    d = d * (1.0 / len);
    if (!(std::fabs(m::dot(d, nq)) > 0.2)) continue;  // a clear crossing, not a graze
    d = d * (0.5 + (rng.uniform() + 1.0));             // not unit
    const double tq = rng.uniform() * 40.0;
    const Line l{q - d * tq, d};
    ++tried;
    const LineTorusHits h = g::intersect(l, tor);
    const double scale = big + r + std::fabs(tq) * std::sqrt(m::dot(d, d));
    bool found = false;
    for (int k = 0; k < h.count; ++k) {
      const double t = h.t[static_cast<std::size_t>(k)];
      found = found || std::fabs(t - tq) * std::sqrt(m::dot(d, d)) <= 1e-9 * scale;
      bad += std::fabs(g::signed_distance(tor, g::point_at(l, t))) <= 1e-9 * scale ? 0 : 1;
      if (k > 0) bad += t >= h.t[static_cast<std::size_t>(k - 1)] ? 0 : 1;
    }
    bad += found ? 0 : 1;
    for (int k = h.count; k < 4; ++k) bad += !(h.t[static_cast<std::size_t>(k)] < 0.0) && !(h.t[static_cast<std::size_t>(k)] > 0.0) ? 0 : 1;
    // Every sign change of the signed distance along the line (sampled over the torus's reach) is
    // one of the hits.
    const double reach = 2.0 * (big + r) / std::sqrt(m::dot(d, d));
    const double tc = tq - m::dot(l.dir, (l.origin + d * tq) - pl->origin) / m::dot(d, d);  // closest approach
    double prev = g::signed_distance(tor, g::point_at(l, tc - reach));
    for (int s = 1; s <= 4000; ++s) {
      const double ts = tc - reach + 2.0 * reach * s / 4000.0;
      const double cur = g::signed_distance(tor, g::point_at(l, ts));
      if ((prev < 0.0) != (cur < 0.0)) {
        const double t_lo = ts - 2.0 * reach / 4000.0;
        bool hit = false;
        for (int k = 0; k < h.count; ++k) {
          const double t = h.t[static_cast<std::size_t>(k)];
          hit = hit || (t >= t_lo - 1e-9 * scale && t <= ts + 1e-9 * scale);
        }
        bad += hit ? 0 : 1;
      }
      prev = cur;
    }
  }
  CAD_CHECK(tried > 200);
  CAD_CHECK(bad == 0);
}

CAD_TEST(degenerate_input) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  CAD_CHECK(g::intersect(Line{Point3{0, 0, 0}, Vec3{0, 0, 0}}, kT).count == 0);
  CAD_CHECK(g::intersect(Line{Point3{0, 0, 0}, Vec3{nan, 0, 0}}, kT).count == 0);
  CAD_CHECK(g::intersect(Line{Point3{nan, 0, 0}, Vec3{1, 0, 0}}, kT).count == 0);
  CAD_CHECK(g::intersect(Line{Point3{0, inf, 0}, Vec3{1, 0, 0}}, kT).count == 0);
  CAD_CHECK(g::intersect(Line{Point3{0, 0, 0}, Vec3{1, 0, 0}}, Torus{Plane{}, nan, 2.0}).count == 0);
}

CAD_TEST(pinned_bits) {
  // A skew line against a tilted torus: these exact doubles follow from the stated formulas and
  // poly_roots_in, in every build.
  const std::optional<Plane> pl = g::make_plane(Point3{1, 2, 3}, Vec3{0.3, -0.2, 1.0}, Vec3{1, 0, 0}, 1e-6);
  CAD_CHECK(pl.has_value());
  if (!pl) return;
  const LineTorusHits h = g::intersect(Line{Point3{-9, 1.5, 3.25}, Vec3{1.0, 0.1, -0.05}}, Torus{*pl, 4.0, 1.5});
  CAD_CHECK(h.count == 4);
  CAD_CHECK_EXACT(h.t[0], 0x1.4c2857fef0847p+2);
  CAD_CHECK_EXACT(h.t[1], 0x1.be843f8b018d8p+2);
  CAD_CHECK_EXACT(h.t[2], 0x1.8c23f28d4880fp+3);
  CAD_CHECK_EXACT(h.t[3], 0x1.e69f0a5ebb4d1p+3);
}
