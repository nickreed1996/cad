// sketch_loop.hpp — sketch_loop(): the lines of a sketch taken as one closed loop, which is the
// outline of a profile (SPEC §4.2, D-050, docs/algorithms/sketch.md). Pure bookkeeping on point and
// line indices: it reads no positions and decides nothing about where the outline lies.
//
// The elements may be lines or arcs (D-055). An arc takes part by its two ends, exactly like a line;
// its center is not an end, so a center no element ends on is ignored like any construction point.
// "line" below means either kind: the only place the kind is read is step 5, and the center index is
// read nowhere here.
//
// D-050 says the profile of a sketch is its lines taken as one closed loop — every point used by
// exactly two lines. Given the lines as collect_sketch_points reads them (pairs of point indices),
// the walk returns the loop's points in walking order and which line each edge of the loop is, or
// says by index what is wrong:
//
//     points a b c d (0 1 2 3);  line a b, line c d, line d a, line b c
//     -> points 0 1 2 3;  edges 0 3 1 2
//
// edge k runs from points[k] to points[k + 1], the last one back to points[0]; edges[k] is the line
// it is.
//
// The steps, in this order:
// 1. No lines: `empty`.
// 2. Count for each point how many line ends are on it (a line counts once at its p and once at its
//    q). Then for i = 0 .. point_count - 1, in order: the first point whose count is 1 gives `open`,
//    at = i; the first whose count is more than 2 gives `branching`, at = i — whichever such point
//    comes first by index decides. A point with count 0 is not part of the outline and is ignored.
// 3. The walk. Every line starts unused. start = lines[0].p; cur = lines[0].q; the loop's points
//    begin with `start`, its edges with 0; line 0 is used. While cur != start:
//    - append cur to the points;
//    - next = the LOWEST unused line that has cur as its p or its q; mark it used; append it to the
//      edges;
//    - cur = the other end of that line.
//    (After step 2 every point on a line has exactly two line ends, so `next` always exists.)
// 4. If a line is still unused: `split`, at = the lowest such line.
// 5. If the loop has fewer than 3 points: `too_few`, unless it has exactly 2 and one of its two
//    edges is an arc — that one encloses an area and passes (D-055).
// 6. Otherwise the points and the edges. error none, at 0.
// On every error points and edges are empty: they are collected in local vectors and moved into the
// result only in step 6.
//
// Why.
// - D-050: the outline of a profile is ONE closed loop. A point on one line is a gap in the outline
//   (`open`); a point on three is two outlines sharing a corner (`branching`); two separate loops
//   (`split`) would be an outline with an island, which the profile ops do not build.
// - The point or line at fault is returned so the message can name it (the point by its name, the
//   line as e<k + 1>).
// - The walk starts with the first line in the direction it is written, so the order of the result is
//   decided by the file and nothing else (D-004). Which way round the loop runs is not judged here:
//   the polygon profile takes either.
// - edges[k] says which line each edge of the loop is, because the lines may be written in any order
//   and either way round; faces made from the loop can then be traced to the line that made them.
// - Points no line uses are allowed: a sketch may hold construction points.
// - Whether the outline crosses itself is not looked at: that needs positions, and the polygon
//   profile refuses it.
// - A closed outline needs at least two edges that are not the same segment: two lines between the
//   same two points enclose nothing, which is `too_few`; a line and an arc, or two arcs, between the
//   same two points enclose an area, so those two-point loops are not too few (D-055). `too_few` is
//   checked after `split` so that a file with a second loop hears about that first.
//
// Cost: O(lines²) for the walk — sketches have tens of lines. Reads its inputs only, so it is safe
// to call concurrently on shared read-only inputs.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/model/sketch_points.hpp"

namespace cad::model {

// Why sketch_loop stopped. none on success; on an error points and edges are empty and `at` says
// which point or line is at fault, as each value below spells out.
enum class SketchLoopError : std::uint8_t {
  none,       // 0  the lines are one closed loop
  empty,      // 1  the sketch has no lines
  open,       // 2  a point is used by exactly one line (at = that point)
  branching,  // 3  a point is used by more than two lines (at = that point)
  split,      // 4  the lines make more than one loop (at = a line not in the first one)
  too_few,    // 5  the loop has fewer than three points, or exactly two with no arc among its edges
};

// The result of sketch_loop. On success error == none, points and edges as described there and at 0.
// On an error points and edges are empty and at names the point or line at fault.
struct SketchLoop {
  SketchLoopError error = SketchLoopError::none;
  std::vector<std::size_t> points;  // the loop's point indices in walking order; empty on error
  std::vector<std::size_t> edges;   // edges[k]: the index of the line from points[k] to the next
                                    // point (the last one back to points[0]); empty on error
  std::size_t at = 0;               // the point or line at fault, see the enum; else 0
};

// The lines of a sketch walked into the one closed loop that is its profile's outline (D-050): the
// steps and their order are at the top of this file. Inputs: point_count is the number of points the
// sketch holds, including points no line uses, and lines are the lines in file order, lines[k] the
// edge the file calls e<k + 1>. Result: error none with the loop's points in walking order and
// edges[k] the line of the edge from points[k] to the next point (the last one back to points[0]);
// or, for the empty sketch, a point used by one line, a point used by more than two lines, more
// than one loop or a loop of fewer than three points whose two edges are both lines — the matching
// error with an empty result and at = the at-fault point or line.
// Precondition (not checked): every lines[k].p and .q is < point_count, and p != q — both are what
// collect_sketch_points guarantees.
// Cost: O(lines²). Reads its inputs only.
inline SketchLoop sketch_loop(std::size_t point_count, std::span<const SketchLine> lines) {
  SketchLoop out;
  // 1: a sketch with no lines has no outline.
  if (lines.empty()) {
    out.error = SketchLoopError::empty;
    return out;
  }

  // 2: the line ends on each point, then the two faults in point order.
  std::vector<std::size_t> count(point_count, 0);
  for (const SketchLine& ln : lines) {
    ++count[ln.p];
    ++count[ln.q];
  }
  for (std::size_t i = 0; i < point_count; ++i) {
    if (count[i] == 1u) {
      out.error = SketchLoopError::open;
      out.at = i;
      return out;
    }
    if (count[i] > 2u) {
      out.error = SketchLoopError::branching;
      out.at = i;
      return out;
    }
  }

  // 3: the walk, from lines[0] in the direction that line is written.
  std::vector<char> used(lines.size(), 0);
  std::vector<std::size_t> pts;
  std::vector<std::size_t> eds;
  pts.reserve(lines.size());
  eds.reserve(lines.size());
  const std::size_t start = lines[0].p;
  std::size_t cur = lines[0].q;
  used[0] = 1;
  pts.push_back(start);
  eds.push_back(0);
  while (cur != start) {
    pts.push_back(cur);
    std::size_t next = lines.size();
    for (std::size_t k = 0; k < lines.size(); ++k) {
      if (used[k] != 0) continue;
      if (lines[k].p == cur || lines[k].q == cur) {
        next = k;
        break;
      }
    }
    used[next] = 1;
    eds.push_back(next);
    cur = (lines[next].p == cur) ? lines[next].q : lines[next].p;
  }

  // 4: a line the walk never reached belongs to another loop.
  for (std::size_t k = 0; k < lines.size(); ++k) {
    if (used[k] == 0) {
      out.error = SketchLoopError::split;
      out.at = k;
      return out;
    }
  }

  // 5: two elements between the same two points, both of them lines — the same segment there and
  // back. With an arc among them the two points do enclose an area, so that loop passes (D-055).
  const bool arc_of_two = pts.size() == 2u && (lines[eds[0]].arc || lines[eds[1]].arc);
  if (pts.size() < 3u && !arc_of_two) {
    out.error = SketchLoopError::too_few;
    return out;
  }

  // 6: the loop.
  out.points = std::move(pts);
  out.edges = std::move(eds);
  return out;
}

}  // namespace cad::model
