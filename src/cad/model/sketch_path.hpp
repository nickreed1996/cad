// sketch_path.hpp — sketch_path(): the elements of a sketch taken as ONE path, which may be a closed
// loop or an open chain (D-057 point 2, docs/algorithms/sketch.md). Pure bookkeeping on point and
// element indices like sketch_loop: it reads no positions and decides nothing about where the path
// lies.
//
// sketch_loop is the outline of a profile and refuses a sketch with a free end (D-050). A curve
// patterned along may be open — a row of holes along one line, an arc, or a run of them — so the
// caller needs the walk without that rule. The closed case is sketch_loop itself: a loop can never
// be walked two different ways by the two functions.
//
// The elements may be lines or arcs, as in sketch_loop: an arc takes part by its two ends and its
// center is not an end, so a center no element ends on is ignored like any construction point.
// "element" below means either kind; neither the kind nor the center index is read here.
//
// Example, an open chain. Points a b c d (0 1 2 3); element 0 runs b to c, element 1 a to b,
// element 2 c to d:
//     -> closed false; points 0 1 2 3; edges 1 0 2
// The chain starts at its lower-numbered end (a), so edge 0 of the result is element 1, the one the
// file wrote second.
//
// The steps, in this order, the first failure ending the call with points and edges empty and closed
// false:
// 1. No elements: `empty`.
// 2. Count for each point how many element ends are on it (an element counts once at its p and once
//    at its q; an arc's center is not counted). Then for i = 0 .. point_count - 1, in order: the
//    first point whose count is more than 2 gives `branching`, at = i. A count of 1 is not an error
//    here; a count of 0 is not part of the path and is ignored.
// 3. If no point has count 1, the elements can only be closed: r = sketch_loop(point_count, lines)
//    and its error, at, points and edges are copied out of it, with closed true on success. However
//    r stopped — including `too_few` or `split` — that is the answer; `open` cannot come out of it,
//    because step 3 is only reached when no point has count 1.
// 4. Otherwise the open walk. Every element starts unused. start = the LOWEST point whose count is 1;
//    the points begin with start, cur = start. Repeat:
//    - next = the LOWEST unused element that has cur as its p or its q; if there is none, stop;
//    - mark next used; append it to the edges; cur = the other end of that element; append cur to
//      the points.
// 5. If an element is still unused: `split`, at = the lowest such element.
// 6. Otherwise the chain: error none, closed false, the points and the edges, at 0.
//
// Why.
// - A pattern is placed from one end of its path, so which end is first has to be decided by the
//   file and nothing else (D-004): it is the lower-numbered end point, the order of the `point`
//   statements. Starting instead at the first element as written would start in the middle of the
//   chain whenever that element is not at an end.
// - points holds one more point than edges, walking from the chain's first end to its last; edges[k]
//   is the element from points[k] to points[k + 1]. Which way round the chain runs is not judged
//   here, only that it runs from the lower-numbered end.
// - A point on three elements is two paths sharing a point (`branching`), exactly as in a profile.
//   Two pieces are `split`: the walk from the first end reaches only its own chain. More than two
//   free ends also ends up `split` — after the walk from the lowest end, some element is left over —
//   and never a shorter error, because step 2 lets any number of ends through.
// - sketch_path never returns `open`: an open chain is a success here. A closed sketch that
//   sketch_loop dislikes keeps its verdict (`too_few` for two lines between the same two points,
//   `split` for two loops) and reaches the caller unchanged through step 3.
//
// Cost: O(elements²) for either walk — sketches have tens of elements. Reads its inputs only, so it
// is safe to call concurrently on shared read-only inputs.
#pragma once

#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "cad/model/sketch_loop.hpp"
#include "cad/model/sketch_points.hpp"

namespace cad::model {

// The result of sketch_path. On success error == none, closed says whether the path is a loop (true)
// or a chain (false), points and edges are as described on sketch_path, and at is 0. On an error
// points and edges are empty, closed is false, and at names the point or element at fault.
struct SketchPath {
  SketchLoopError error = SketchLoopError::none;
  bool closed = false;              // true for a closed loop; false for an open chain and on error
  std::vector<std::size_t> points;  // closed: as sketch_loop; open: the chain's points from its first
                                    // end to its last (one more than edges); empty on error
  std::vector<std::size_t> edges;   // edges[k]: the element from points[k] to points[k + 1] (closed:
                                    // the last one back to points[0]); empty on error
  std::size_t at = 0;               // the point or element at fault, as in SketchLoop; else 0
};

// The elements of a sketch as one path: the closed loop sketch_loop returns, or the open chain the
// pattern of D-057 point 2 is spaced along. The steps and their order are at the top of this file.
// Inputs: point_count is the number of points the sketch holds, including points no element uses,
// and lines are the elements in file order, lines[k] the element the file calls e<k + 1>.
// Result: closed true with sketch_loop's points and edges, or closed false with the open chain's
// points from its lowest-numbered end and edges[k] the element between points[k] and points[k + 1];
// or the matching error — `empty`, `branching`, or whatever sketch_loop made of a sketch with no
// free end — with an empty result and at = the at-fault point or element. `open` is never returned.
// Precondition (not checked): every lines[k].p and .q is < point_count, and p != q — both are what
// collect_sketch_points guarantees.
// Cost: O(elements²). Reads its inputs only.
inline SketchPath sketch_path(std::size_t point_count, std::span<const SketchLine> lines) {
  SketchPath out;
  // 1: a sketch with no elements has no path.
  if (lines.empty()) {
    out.error = SketchLoopError::empty;
    return out;
  }

  // 2: the element ends on each point, then the branching fault in point order. `one` remembers
  // whether any point is a free end, which decides between the closed and the open case.
  std::vector<std::size_t> count(point_count, 0);
  for (const SketchLine& ln : lines) {
    ++count[ln.p];
    ++count[ln.q];
  }
  bool one = false;
  for (std::size_t i = 0; i < point_count; ++i) {
    if (count[i] > 2u) {
      out.error = SketchLoopError::branching;
      out.at = i;
      return out;
    }
    if (count[i] == 1u) one = true;
  }

  // 3: no free end — the sketch can only be a loop, so it is sketch_loop's answer verbatim.
  if (!one) {
    SketchLoop r = sketch_loop(point_count, lines);
    out.error = r.error;
    out.closed = (r.error == SketchLoopError::none);
    out.points = std::move(r.points);
    out.edges = std::move(r.edges);
    out.at = r.at;
    return out;
  }

  // 4: the open walk, from the lowest free end so the first element of the result is decided by the
  // order of the `point` statements (D-004).
  std::size_t start = 0;
  for (; start < point_count; ++start) {
    if (count[start] == 1u) break;
  }
  std::vector<char> used(lines.size(), 0);
  std::vector<std::size_t> pts;
  std::vector<std::size_t> eds;
  pts.reserve(lines.size() + 1u);
  eds.reserve(lines.size());
  pts.push_back(start);
  std::size_t cur = start;
  for (;;) {
    std::size_t next = lines.size();
    for (std::size_t k = 0; k < lines.size(); ++k) {
      if (used[k] != 0) continue;
      if (lines[k].p == cur || lines[k].q == cur) {
        next = k;
        break;
      }
    }
    if (next == lines.size()) break;
    used[next] = 1;
    eds.push_back(next);
    cur = (lines[next].p == cur) ? lines[next].q : lines[next].p;
    pts.push_back(cur);
  }

  // 5: an element the walk never reached belongs to another piece.
  for (std::size_t k = 0; k < lines.size(); ++k) {
    if (used[k] == 0) {
      out.error = SketchLoopError::split;
      out.at = k;
      return out;
    }
  }

  // 6: the chain.
  out.points = std::move(pts);
  out.edges = std::move(eds);
  return out;
}

}  // namespace cad::model
