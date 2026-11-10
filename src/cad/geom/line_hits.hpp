// line_hits.hpp — LineHits, the return value of the line-surface intersections.
//
// One small value type shared by every intersection of a Line with a surface, so the callers do not
// need a container and the count stays explicit: cad/geom/line_cylinder.hpp returns it now, and the
// sphere and cone intersections will return it too (a line can cross a torus four times, so that one
// needs a larger type). It carries no tolerance of its own
// (AGENTS.md rule 4); the tolerance is the parameter of the intersection that fills it.
#pragma once

#include <array>

namespace cad::geom {

// Where a line meets a surface: count is 0, 1 or 2, and the first count entries of t are the line
// parameters of the meeting points (point_at(line, t[i])), in ascending order; the rest stay 0.0.
// count 1 is a tangent line (a double root, reported once). Other line-surface intersections
// (sphere, cone) will return this too.
struct LineHits {
  int count = 0;
  std::array<double, 2> t{0.0, 0.0};
};

}  // namespace cad::geom
