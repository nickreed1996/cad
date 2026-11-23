// drill_sizes.hpp — the built-in table of standard drill diameters and the lookup that names the size
// a diameter is closest to (SPEC §5.4 bullet 6: "standard thread and drill sizes only (from a project
// table)"). Threads are already limited to a table (thread sizes, T-134); this is the same restriction
// for a drilled hole's diameter. A `check` result for a hole whose diameter is not in the table is a
// later task, and so is a project's own table — that needs syntax that is not decided yet, so the table
// here is built in.
//
// The two series, all in millimetres:
//   metric: every 0.1mm from 1.0 to 13.0 (1.0, 1.1, ..., 13.0) and every 0.5mm from 13.0 to 25.0
//           (13.0, 13.5, ..., 25.0);
//   inch: every 1/64 inch from 1/64 to 32/64 (= 1/2 inch), i.e. j * 25.4 / 64 for j = 1 .. 32.
//
// Why a tolerance: a diameter usually arrives from unit conversion and arithmetic rather than being
// typed, and 0.25in is 6.35mm only to rounding. kDrillTol says how far a diameter may be from a table
// size and still be called that size, so the caller can tell "6.35, an inch size" from "6.04, which is
// closest to 6.0 but is not a standard size".
//
// Why metric is named first for a size in both series: 12.7mm (= 1/2 inch) is the only such size in the
// range, and naming the metric series is what the metric table's own entry says. The rule is fixed so
// the answer does not depend on which series the search happened to test first.
//
// Why the bounds are tested before std::lround: lround's result is unspecified when the value is out of
// range of long, and a diameter can be astronomically large. Clamping first means lround only ever sees
// a value inside [1, 130], so the nearest size is defined for every finite positive input.
//
// Cost: O(1) — no table is held in memory; the nearest size is computed from the diameter by
// arithmetic on fixed steps. Thread safety: pure; standard_drill reads nothing outside its argument.
//
// Only <cmath> and <cstdint>.
#pragma once

#include <cmath>
#include <cstdint>

namespace cad::check {

// How far, in millimetres, a diameter may be from a table size and still be that size.
inline constexpr double kDrillTol = 1e-6;

// Which series a diameter belongs to. none: not a standard size.
enum class DrillSeries : std::uint8_t { none, metric, inch };

struct DrillSize {
  DrillSeries series = DrillSeries::none;
  double nearest = 0.0; // the closest table size in millimetres; 0 when the input is no diameter
};

// The closest standard drill diameter to d, d a diameter in millimetres. The steps, exactly (D-004: the
// same arithmetic in every build):
//   1. If !std::isfinite(d) || !(d > 0.0): return {none, 0.0}.
//   2. The nearest metric size m:
//      - if d < 13.0: x = d * 10.0; k = 10 when !(x > 10.0), 130 when x > 130.0, else std::lround(x);
//        m = static_cast<double>(k) / 10.0;
//      - else: x = d * 2.0; k = 50 when x > 50.0, else std::lround(x); m = static_cast<double>(k) / 2.0.
//   3. The nearest inch size i: y = d * 64.0 / 25.4; j = 1 when !(y > 1.0), 32 when y > 32.0, else
//      std::lround(y); i = static_cast<double>(j) * 25.4 / 64.0.
//   4. em = std::fabs(d - m); ei = std::fabs(d - i). nearest = em <= ei ? m : i.
//   5. series = metric when em <= kDrillTol; else inch when ei <= kDrillTol; else none.
//      (So 12.7, which is in both, is metric.)
// Examples: 6.0 -> {metric, 6.0}; 6.35 -> {inch, 6.35}; 6.04 -> {none, 6.0}; 0.9 -> {none, 1.0};
// 100.0 -> {none, 25.0}; 0.0, -6.0, NaN, infinity -> {none, 0.0}.
// Only + - * / and std::lround, std::fabs and std::isfinite are used, so the result is bit-identical in
// every build. No double is compared with == or !=.
inline DrillSize standard_drill(double d) noexcept {
  if (!std::isfinite(d) || !(d > 0.0))
    return {DrillSeries::none, 0.0};

  double m = 0.0;
  if (d < 13.0) {
    const double x = d * 10.0;
    long k = 10;
    if (x > 130.0)
      k = 130;
    else if (x > 10.0)
      k = std::lround(x);
    m = static_cast<double>(k) / 10.0;
  } else {
    const double x = d * 2.0;
    const long k = (x > 50.0) ? 50 : std::lround(x);
    m = static_cast<double>(k) / 2.0;
  }

  const double y = d * 64.0 / 25.4;
  long j = 1;
  if (y > 32.0)
    j = 32;
  else if (y > 1.0)
    j = std::lround(y);
  const double i = static_cast<double>(j) * 25.4 / 64.0;

  const double em = std::fabs(d - m);
  const double ei = std::fabs(d - i);
  DrillSize out;
  out.nearest = (em <= ei) ? m : i;
  if (em <= kDrillTol)
    out.series = DrillSeries::metric;
  else if (ei <= kDrillTol)
    out.series = DrillSeries::inch;
  return out;
}

}  // namespace cad::check
