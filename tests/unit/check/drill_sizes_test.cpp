// drill_sizes_test.cpp — acceptance tests for T-234: standard_drill in cad/check/drill_sizes.hpp, the
// built-in table of standard drill diameters (SPEC §5.4 "standard thread and drill sizes only").
//
// - metric: every 0.1 from 1.0 to 13.0 and every 0.5 from 13.0 to 25.0;
// - inch: every 1/64 in from 1/64 to 1/2 in, in millimetres;
// - a diameter within kDrillTol of a size is that size, one further away is not;
// - a size in both series is metric; `nearest` is the closest size of either series;
// - zero, negative and non-finite diameters are in no series and have nearest 0.
#include "cad/check/drill_sizes.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <limits>

namespace c = cad::check;

namespace {

bool is(double d, c::DrillSeries s, double nearest) {
  const c::DrillSize r = c::standard_drill(d);
  return r.series == s && std::fabs(r.nearest - nearest) < 1e-12;
}

}  // namespace

CAD_TEST(metric_sizes) {
  for (int k = 10; k <= 130; ++k) {
    const double d = static_cast<double>(k) / 10.0;
    CAD_CHECK(is(d, c::DrillSeries::metric, d));
  }
  for (int k = 26; k <= 50; ++k) {
    const double d = static_cast<double>(k) / 2.0;
    CAD_CHECK(is(d, c::DrillSeries::metric, d));
  }
  CAD_CHECK(is(3.3, c::DrillSeries::metric, 3.3) && is(6.8, c::DrillSeries::metric, 6.8));
  // Above 13 only the halves.
  CAD_CHECK(is(13.2, c::DrillSeries::none, 13.0) && is(13.3, c::DrillSeries::none, 13.5));
  CAD_CHECK(is(24.8, c::DrillSeries::none, 25.0) && is(20.1, c::DrillSeries::none, 20.0));
  // Between two tenths.
  CAD_CHECK(is(6.04, c::DrillSeries::none, 6.0) && is(6.07, c::DrillSeries::none, 6.1));
  // Outside the table.
  CAD_CHECK(is(0.9, c::DrillSeries::none, 1.0) && is(0.95, c::DrillSeries::none, 1.0));
  CAD_CHECK(is(25.4, c::DrillSeries::none, 25.0) && is(100.0, c::DrillSeries::none, 25.0));
  CAD_CHECK(is(1e300, c::DrillSeries::none, 25.0));
}

CAD_TEST(inch_sizes) {
  for (int k = 1; k <= 31; ++k) {
    const double d = static_cast<double>(k) * 25.4 / 64.0;
    CAD_CHECK(is(d, c::DrillSeries::inch, d));
  }
  CAD_CHECK(is(6.35, c::DrillSeries::inch, 6.35) && is(3.175, c::DrillSeries::inch, 3.175));
  CAD_CHECK(is(0.396875, c::DrillSeries::inch, 0.396875));
  // 1/2 in is 12.7: in both series, and metric is the one named.
  CAD_CHECK(is(12.7, c::DrillSeries::metric, 12.7));
  // The nearest size may be an inch one.
  CAD_CHECK(is(3.18, c::DrillSeries::none, 3.175) && is(6.36, c::DrillSeries::none, 6.35));
  CAD_CHECK(is(0.5, c::DrillSeries::none, 0.396875) && is(0.7, c::DrillSeries::none, 0.79375));
  CAD_CHECK(is(0.1, c::DrillSeries::none, 0.396875) && is(1e-300, c::DrillSeries::none, 0.396875));
  // No inch size above 1/2 in: 33/64 in is 13.096875.
  CAD_CHECK(is(13.096875, c::DrillSeries::none, 13.0));
}

CAD_TEST(tolerance) {
  CAD_CHECK(c::kDrillTol > 0.9e-6 && c::kDrillTol < 1.1e-6);
  CAD_CHECK(is(6.0000005, c::DrillSeries::metric, 6.0) && is(5.9999995, c::DrillSeries::metric, 6.0));
  CAD_CHECK(is(6.000002, c::DrillSeries::none, 6.0) && is(5.999998, c::DrillSeries::none, 6.0));
  CAD_CHECK(is(6.3500005, c::DrillSeries::inch, 6.35) && is(6.350002, c::DrillSeries::none, 6.35));
  // Either side of 13, where the step changes, and at the ends of the table.
  CAD_CHECK(is(12.9999995, c::DrillSeries::metric, 13.0) && is(13.0000005, c::DrillSeries::metric, 13.0));
  CAD_CHECK(is(0.9999995, c::DrillSeries::metric, 1.0) && is(25.0000005, c::DrillSeries::metric, 25.0));
  CAD_CHECK(is(12.96, c::DrillSeries::none, 13.0));
}

CAD_TEST(not_a_diameter) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const double d : {0.0, -0.0, -6.0, inf, -inf, nan}) {
    const c::DrillSize r = c::standard_drill(d);
    CAD_CHECK(r.series == c::DrillSeries::none && !(r.nearest > 0.0) && !(r.nearest < 0.0));
  }
  const c::DrillSize none{};
  CAD_CHECK(none.series == c::DrillSeries::none && !(none.nearest > 0.0) && !(none.nearest < 0.0));
}
