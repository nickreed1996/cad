# D-008: Line-surface intersections solve from the closest approach
Status: Accepted
Date: 2026-11-10

## Context
A line meets a cylinder or a sphere where a quadratic in the line parameter t is zero. T-036 built
that quadratic straight from the line's origin and passed it to solve_quadratic (T-021). Its constant
term is |w|^2 - r^2, where w is the offset of the origin from the axis or centre. When the origin is D
away and the radius is r, that term is rounded at the scale of D^2, so near tangency the hits lose
digits in proportion to (D/r)^2. Lines in CAD often have their origin far from the surface they are
cut against: an edge line starts at a vertex, and a 2 mm hole can be 1 m from it, which is D/r = 1000.

Measured (unit cylinder, line at distance h from the axis, origin D away, error of the first hit
against a long double reference):

| D | h | quadratic from origin | shifted to closest approach |
|---|---|---|---|
| 1e3 | 0.999 | 3.2e-10 | 3.2e-14 |
| 1e3 | 0.999999 | 5.7e-9 | 2.2e-14 |
| 1e5 | 0.999 | 1.1e-6 | 4.2e-13 |
| 1e5 | 0.999999 | 3.3e-5 | 4.3e-12 |

## Decision
Every line-surface intersection first moves to the line's point of closest approach to the axis or
centre, t0, and solves there: with f the offset of that point (perpendicular to the line), the hits
are t0 - s and t0 + s, where s = sqrt((r^2 - |f|^2) / a). f itself is still rounded at the scale of
D (it is the origin offset plus the direction times t0), so r^2 - |f|^2 is off by about eps * r * D
instead of eps * D^2: the loss grows with D/r instead of (D/r)^2, as the table shows. The exact formulas are fixed in
each task file and header (D-004). Tangency is still decided by an exact sign, now of r^2 - |f|^2.
This follows E. Haines, J. Guenther and T. Akenine-Möller, "Precision Improvements for Ray/Sphere
Intersection", Ray Tracing Gems (2019), chapter 7.

## Alternatives
- *Keep the plain quadratic with solve_quadratic.* Its corrected discriminant fixes cancellation
  between b^2 and 4ac, but not the rounding of c itself, which is where the far-origin error comes
  from. It gives small roots to full relative accuracy when the origin is near the surface; the
  shifted form gives them to full absolute accuracy only (error about eps * |t0|), which is what a
  geometric tolerance measures.
- *Shift, then call solve_quadratic on the shifted problem.* Same accuracy, more operations, and a
  linear term that is only nearly zero.

## Consequences
- line_cylinder.hpp (T-036) is rewritten to this form (T-038) and its test that pinned the relative
  accuracy of a small root is replaced by a far-origin near-tangent test.
- Cones and tori will follow the same rule where their equations allow it.

## Enforcement
Each intersection test includes a far-origin, near-tangent case checked against a reference.
