// solve_test.cpp — acceptance tests for T-369: the damped Gauss-Newton solver of a sketch
// (cad/sketch/solve.hpp: SolveStatus, SolveResult, kLambdaStart, kLambdaMin, solve; SPEC §4.2.3,
// docs/algorithms/sketch.md).
//
// - a sketch whose residuals are already within the tolerance is solved in 0 iterations and its
//   points are not touched; the test is on the largest residual, not on a sum;
// - a roughly drawn rectangle solves to the exact one; a linear sketch and a lone distance solve in
//   the number of iterations the fixed damping schedule gives;
// - under-constrained: points no constraint mentions keep their bits, the others move as little as
//   needed; of two solutions the one on the side where the point was drawn is found;
// - the iteration limit: `iterations` counts the steps tried, and the result names the largest
//   residual left and the constraint it belongs to;
// - contradictory constraints and two points drawn at one place end as not_converged;
// - bad input (tolerance, coordinates, constraints) is refused with the points untouched;
// - the same input gives the same bits twice.
#include "cad/sketch/solve.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace s = cad::sketch;
using K = s::ConstraintKind;
using St = s::SolveStatus;

namespace {

bool near(double a, double b, double tol = 1e-7) { return std::fabs(a - b) <= tol; }

s::Constraint con(K kind, std::uint32_t p, std::uint32_t q = 0, double a = 0.0, double b = 0.0) {
  s::Constraint c;
  c.kind = kind;
  c.p = p;
  c.q = q;
  c.a = a;
  c.b = b;
  return c;
}

// The largest |residual| of cs at x, by the constraints header itself.
double worst_at(const std::vector<s::Constraint>& cs, const std::vector<double>& x) {
  std::vector<double> r;
  std::vector<double> jac;
  if (!s::evaluate(cs, x, r, jac)) return -1.0;
  double w = 0.0;
  for (const double v : r) w = std::fabs(v) > w ? std::fabs(v) : w;
  return w;
}

double sum_sq_at(const std::vector<s::Constraint>& cs, const std::vector<double>& x) {
  std::vector<double> r;
  std::vector<double> jac;
  if (!s::evaluate(cs, x, r, jac)) return -1.0;
  double t = 0.0;
  for (const double v : r) t += v * v;
  return t;
}

// The rectangle of the design note: a fixed at the origin, 40 wide, 30 high, d above a.
// Points 0 = a, 1 = b, 2 = c, 3 = d.
std::vector<s::Constraint> rectangle() {
  return {con(K::fixed, 0, 0, 0.0, 0.0), con(K::horizontal, 0, 1),     con(K::vertical, 1, 2), con(K::horizontal, 2, 3),
          con(K::distance, 0, 1, 40.0),  con(K::distance, 1, 2, 30.0), con(K::vertical, 3, 0)};
}
const std::vector<double> kDrawn = {0.0, 0.0, 38.0, 1.0, 41.0, 29.0, 0.0, 30.0};

bool is_rectangle(const std::vector<double>& x) {
  const std::vector<double> want = {0.0, 0.0, 40.0, 0.0, 40.0, 30.0, 0.0, 30.0};
  for (std::size_t i = 0; i < 8; ++i)
    if (!near(x[i], want[i])) return false;
  return true;
}

const double kTol = 1e-9;

}  // namespace

CAD_TEST(constants) {
  CAD_CHECK(s::kLambdaStart == 1e-3);
  CAD_CHECK(s::kLambdaMin == 1e-12);
}

CAD_TEST(already_solved) {
  {  // No constraints, with and without points: solved, nothing to report.
    std::vector<double> none;
    const s::SolveResult a = s::solve({}, none, kTol, 10);
    CAD_CHECK(a.status == St::solved && a.iterations == 0u && a.worst == 0.0 && a.worst_constraint == 0u);
    std::vector<double> x = {1.0, 2.0, 3.0, 4.0};
    const s::SolveResult b = s::solve({}, x, kTol, 0);
    CAD_CHECK(b.status == St::solved && b.iterations == 0u && b.worst == 0.0);
    CAD_CHECK(x == std::vector<double>({1.0, 2.0, 3.0, 4.0}));
  }
  {  // Residuals 0.6 and -0.6 with a tolerance of 0.7: the largest counts, not the root of a sum (0.85).
    const std::vector<s::Constraint> cs = {con(K::horizontal, 0, 1), con(K::vertical, 1, 0)};
    std::vector<double> x = {0.0, 0.0, 0.6, 0.6};
    const s::SolveResult r = s::solve(cs, x, 0.7, 10);
    CAD_CHECK(r.status == St::solved && r.iterations == 0u);
    CAD_CHECK(near(r.worst, 0.6, 1e-15) && r.worst_constraint == 0u);
    CAD_CHECK(x == std::vector<double>({0.0, 0.0, 0.6, 0.6}));
  }
  {  // A residual exactly at the tolerance is within it, even with no iterations allowed.
    const std::vector<s::Constraint> cs = {con(K::fixed, 0, 0, 1.0, 2.0), con(K::horizontal, 0, 1)};
    std::vector<double> x = {1.0, 2.0, 5.0, 2.5};
    const s::SolveResult r = s::solve(cs, x, 0.5, 0);
    CAD_CHECK(r.status == St::solved && r.iterations == 0u && r.worst == 0.5 && r.worst_constraint == 1u);
    CAD_CHECK(x == std::vector<double>({1.0, 2.0, 5.0, 2.5}));
  }
}

CAD_TEST(rectangle_solves) {
  const std::vector<s::Constraint> cs = rectangle();
  std::vector<double> x = kDrawn;
  const s::SolveResult r = s::solve(cs, x, kTol, 50);
  CAD_REQUIRE(r.status == St::solved);
  CAD_CHECK(is_rectangle(x));
  CAD_CHECK(r.iterations == 4u);
  CAD_CHECK(r.worst <= kTol && r.worst == worst_at(cs, x));

  // Drawn far off, it still solves, in more steps.
  std::vector<double> far = {5.0, -7.0, 20.0, 15.0, 60.0, 10.0, -15.0, 45.0};
  const s::SolveResult f = s::solve(cs, far, kTol, 50);
  CAD_CHECK(f.status == St::solved && is_rectangle(far));
  CAD_CHECK(f.iterations > 4u && f.iterations <= 20u);

  // Redundant but consistent constraints (each said twice) converge too.
  const std::vector<s::Constraint> twice = {con(K::fixed, 0, 0, 0.0, 0.0), con(K::horizontal, 0, 1), con(K::horizontal, 1, 0),
                                            con(K::distance, 0, 1, 40.0), con(K::distance, 1, 0, 40.0)};
  std::vector<double> y = {0.0, 0.0, 38.0, 1.0};
  const s::SolveResult t = s::solve(twice, y, kTol, 50);
  CAD_CHECK(t.status == St::solved && near(y[0], 0.0) && near(y[1], 0.0) && near(y[2], 40.0) && near(y[3], 0.0));
}

CAD_TEST(fixed_schedule) {
  {  // Linear constraints: the damping alone decides the count. The error shrinks by about λ per step
     // with λ = 1e-3, 1e-4, 1e-5: 5 -> 5e-3 -> 5e-7 -> 5e-12.
    const std::vector<s::Constraint> cs = {con(K::fixed, 0, 0, 1.0, 2.0), con(K::coincident, 0, 1)};
    std::vector<double> x = {0.0, 0.0, 5.0, 5.0};
    const s::SolveResult r = s::solve(cs, x, kTol, 50);
    CAD_CHECK(r.status == St::solved && r.iterations == 3u);
    CAD_CHECK(near(x[0], 1.0) && near(x[1], 2.0) && near(x[2], 1.0) && near(x[3], 2.0));
    // Two steps are not enough for 1e-9, and are enough for 1e-5.
    std::vector<double> y = {0.0, 0.0, 5.0, 5.0};
    const s::SolveResult two = s::solve(cs, y, kTol, 2);
    CAD_CHECK(two.status == St::not_converged && two.iterations == 2u && two.worst < 1e-5 && two.worst > 1e-8);
    std::vector<double> z = {0.0, 0.0, 5.0, 5.0};
    const s::SolveResult loose = s::solve(cs, z, 1e-5, 50);
    CAD_CHECK(loose.status == St::solved && loose.iterations == 2u);
  }
  {  // One point drawn 1e100 away from where it is fixed: J is the identity, so a step with damping λ
     // multiplies the error by λ / (1 + λ), and the number of steps reads the schedule off. λ is 1e-3,
     // 1e-4, ..., 1e-12 for steps 1 to 10, so after k of them the error is about
     // 1e100 * 10^-(k (k + 5) / 2). With a tolerance 3 times that, exactly k steps are needed.
    const std::vector<s::Constraint> cs = {con(K::fixed, 0, 0, 0.0, 0.0)};
    for (std::size_t k = 1; k <= 10; ++k) {
      std::vector<double> x = {1e100, 0.0};
      const double tol = 3.0 * std::pow(10.0, 100.0 - static_cast<double>(k * (k + 5)) / 2.0);
      const s::SolveResult r = s::solve(cs, x, tol, 50);
      CAD_CHECK(r.status == St::solved && r.iterations == k);
    }
    // λ stops at kLambdaMin = 1e-12: step 11 multiplies by 1e-12 again (1e25 -> 1e13), not by 1e-13
    // (which would give 1e12), and step 12 gives about 10.
    std::vector<double> x = {1e100, 0.0};
    const s::SolveResult r = s::solve(cs, x, 3e12, 50);
    CAD_CHECK(r.status == St::solved && r.iterations == 12u && r.worst > 1.0 && r.worst < 100.0);
    std::vector<double> y = {1e100, 0.0};
    const s::SolveResult eleven = s::solve(cs, y, 3e12, 11);
    CAD_CHECK(eleven.status == St::not_converged && eleven.worst > 3e12 && eleven.worst < 3e13);
  }
}

CAD_TEST(under_constrained) {
  {  // A lone distance: a and b drawn 38 apart are asked to be 40 apart. Each end moves by 1 along the
     // line between them; the third point, which nothing mentions, keeps its bits.
    const std::vector<s::Constraint> cs = {con(K::distance, 0, 1, 40.0)};
    std::vector<double> x = {0.0, 0.0, 38.0, 0.0, 7.0, 0.1};
    const s::SolveResult r = s::solve(cs, x, kTol, 50);
    CAD_REQUIRE(r.status == St::solved);
    CAD_CHECK(r.iterations == 3u);
    CAD_CHECK(near(x[0], -1.0) && x[1] == 0.0 && near(x[2], 39.0) && x[3] == 0.0);
    CAD_CHECK(x[4] == 7.0 && x[5] == 0.1);
  }
  {  // The same on a slope: (1, 2) and (4, 6) are 5 apart, asked for 10: both ends move 2.5 outwards.
    const std::vector<s::Constraint> cs = {con(K::distance, 0, 1, 10.0)};
    std::vector<double> x = {1.0, 2.0, 4.0, 6.0};
    const s::SolveResult r = s::solve(cs, x, kTol, 50);
    CAD_REQUIRE(r.status == St::solved);
    CAD_CHECK(near(x[0], -0.5) && near(x[1], 0.0) && near(x[2], 5.5) && near(x[3], 8.0));
  }
  {  // The rectangle without its last constraint: d's u is free and stays as drawn (3), exactly.
    std::vector<s::Constraint> cs = rectangle();
    cs.pop_back();
    std::vector<double> x = kDrawn;
    x[6] = 3.0;
    const s::SolveResult r = s::solve(cs, x, kTol, 50);
    CAD_REQUIRE(r.status == St::solved);
    CAD_CHECK(x[6] == 3.0);
    CAD_CHECK(near(x[2], 40.0) && near(x[3], 0.0) && near(x[4], 40.0) && near(x[5], 30.0) && near(x[7], 30.0));
  }
  {  // Two solutions: c is 8 from a (0, 0) and 6 from b (10, 0), so (6.4, 4.8) or (6.4, -4.8). The one
     // on the side where c was drawn is found.
    const std::vector<s::Constraint> cs = {con(K::fixed, 0, 0, 0.0, 0.0), con(K::fixed, 1, 0, 10.0, 0.0),
                                           con(K::distance, 0, 2, 8.0), con(K::distance, 1, 2, 6.0)};
    std::vector<double> up = {0.0, 0.0, 10.0, 0.0, 6.0, 0.01};
    CAD_CHECK(s::solve(cs, up, kTol, 60).status == St::solved && near(up[4], 6.4) && near(up[5], 4.8));
    std::vector<double> down = {0.0, 0.0, 10.0, 0.0, 30.0, -40.0};
    CAD_CHECK(s::solve(cs, down, kTol, 60).status == St::solved && near(down[4], 6.4) && near(down[5], -4.8));
  }
}

CAD_TEST(iteration_limit) {
  const std::vector<s::Constraint> cs = rectangle();
  {  // No iterations allowed: nothing moves; the largest residual is `vertical b c` (41 - 38 = 3).
    std::vector<double> x = kDrawn;
    const s::SolveResult r = s::solve(cs, x, kTol, 0);
    CAD_CHECK(r.status == St::not_converged && r.iterations == 0u && r.worst == 3.0 && r.worst_constraint == 2u);
    CAD_CHECK(x == kDrawn);
  }
  // One to three steps: not there yet, each closer than the last; four are enough.
  double last = 3.0;
  for (std::size_t k = 1; k <= 3; ++k) {
    std::vector<double> x = kDrawn;
    const s::SolveResult r = s::solve(cs, x, kTol, k);
    CAD_CHECK(r.status == St::not_converged && r.iterations == k);
    CAD_CHECK(r.worst < last && r.worst > kTol && r.worst == worst_at(cs, x));
    last = r.worst;
  }
  std::vector<double> x = kDrawn;
  const s::SolveResult r = s::solve(cs, x, kTol, 4);
  CAD_CHECK(r.status == St::solved && r.iterations == 4u && is_rectangle(x));
}

CAD_TEST(not_converged) {
  {  // Point 0 is asked to be at (0, 0) twice and at (3, 0) once. The least-squares point is (1, 0):
     // residuals 1, 1 and -2, so the third constraint (rows 4 and 5) is the one named.
    const std::vector<s::Constraint> cs = {con(K::fixed, 0, 0, 0.0, 0.0), con(K::fixed, 0, 0, 0.0, 0.0),
                                           con(K::fixed, 0, 0, 3.0, 0.0)};
    std::vector<double> x = {0.5, 4.0};
    const double before = sum_sq_at(cs, x);
    const s::SolveResult r = s::solve(cs, x, kTol, 30);
    CAD_CHECK(r.status == St::not_converged && r.iterations == 30u);
    CAD_CHECK(r.worst_constraint == 2u && near(r.worst, 2.0, 1e-6));
    CAD_CHECK(near(x[0], 1.0, 1e-6) && near(x[1], 0.0, 1e-6));
    CAD_CHECK(r.worst == worst_at(cs, x) && sum_sq_at(cs, x) < before);
  }
  {  // The worst residual belongs to a one-row constraint after two-row ones: constraint 2, row 4.
    const std::vector<s::Constraint> cs = {con(K::fixed, 0, 0, 0.0, 0.0), con(K::fixed, 1, 0, 10.0, 0.0),
                                           con(K::distance, 0, 1, 4.0), con(K::horizontal, 0, 1)};
    std::vector<double> x = {0.0, 0.0, 10.0, 0.0};
    const s::SolveResult r = s::solve(cs, x, kTol, 0);
    CAD_CHECK(r.status == St::not_converged && r.worst_constraint == 2u && near(r.worst, 10.5, 1e-12));
  }
  {  // The known limit: two points drawn at one place and joined by a distance do not move, because
     // every derivative is zero there. Every step is refused; the points keep their bits.
    const std::vector<s::Constraint> cs = {con(K::distance, 0, 1, 4.0)};
    std::vector<double> x = {2.0, 3.0, 2.0, 3.0};
    const s::SolveResult r = s::solve(cs, x, kTol, 20);
    CAD_CHECK(r.status == St::not_converged && r.iterations == 20u && r.worst == 2.0 && r.worst_constraint == 0u);
    CAD_CHECK(x == std::vector<double>({2.0, 3.0, 2.0, 3.0}));
  }
}

CAD_TEST(bad_input) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto refused = [](const std::vector<s::Constraint>& cs, const std::vector<double>& x0, double tol) {
    std::vector<double> x = x0;
    const s::SolveResult r = s::solve(cs, x, tol, 50);
    bool same = x.size() == x0.size();
    for (std::size_t i = 0; same && i < x.size(); ++i)
      same = (x[i] == x0[i]) || (std::isnan(x[i]) && std::isnan(x0[i]));
    return r.status == St::bad_input && r.iterations == 0u && r.worst == 0.0 && r.worst_constraint == 0u && same;
  };
  const std::vector<s::Constraint> cs = rectangle();
  // The tolerance must be finite and greater than 0, even when there is nothing to solve.
  for (const double tol : {0.0, -1e-9, inf, -inf, nan}) {
    CAD_CHECK(refused(cs, kDrawn, tol));
    CAD_CHECK(refused({}, {}, tol));
  }
  // Every coordinate must be finite, mentioned by a constraint or not.
  for (const double bad : {inf, -inf, nan}) {
    for (const std::size_t at : {0u, 3u, 7u, 9u}) {
      std::vector<double> x = kDrawn;
      x.push_back(1.0);
      x.push_back(1.0);
      x[at] = bad;
      CAD_CHECK(refused(cs, x, kTol));
    }
    CAD_CHECK(refused({}, {bad, 0.0}, kTol));
  }
  // What evaluate refuses: an odd number of coordinates, a point out of range, a bad distance.
  CAD_CHECK(refused(cs, {0.0, 0.0, 38.0, 1.0, 41.0, 29.0, 0.0}, kTol));
  CAD_CHECK(refused(cs, {0.0, 0.0, 38.0, 1.0, 41.0, 29.0}, kTol));
  CAD_CHECK(refused({con(K::horizontal, 1, 1)}, kDrawn, kTol));
  CAD_CHECK(refused({con(K::horizontal, 0, 1), con(K::distance, 0, 1, 0.0)}, kDrawn, kTol));
  // A default result says bad_input.
  CAD_CHECK(s::SolveResult{}.status == St::bad_input);
}

CAD_TEST(same_bits_twice) {
  const std::vector<s::Constraint> cs = rectangle();
  std::vector<double> a = {5.0, -7.0, 20.0, 15.0, 60.0, 10.0, -15.0, 45.0};
  std::vector<double> b = a;
  const s::SolveResult ra = s::solve(cs, a, kTol, 50);
  const s::SolveResult rb = s::solve(cs, b, kTol, 50);
  CAD_CHECK(a == b && ra.iterations == rb.iterations && ra.worst == rb.worst);
}
