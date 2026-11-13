// boolean_segments.hpp — `boolean_segments`: the segments along which a face of one body meets a face
// of the other, built from the crossings `boolean_points` found (T-114, step 2 of
// docs/algorithms/booleans.md "Method" and "Phase 1").
//
// Why pairing along the line is right. Take a face fa of a and a face fb of b whose planes are not
// parallel. The two faces can only meet on the line L where their planes meet, so walk along L and ask,
// at each point of the walk, whether it is inside fa and whether it is inside fb. Walking along L the
// walk enters or leaves fa exactly where L crosses the boundary of fa, and enters or leaves fb exactly
// where L crosses the boundary of fb; between two such crossings neither answer changes. A piece of L
// inside both therefore starts where the walk enters one face while already inside the other and ends
// where it leaves one while still inside the other. An entry or exit of fa is a crossing of an edge of
// fa with fb — a Crossing with which == 0, whose edge belongs to fa and whose face is fb — and an entry
// or exit of fb is likewise a Crossing with which == 1. In generic position no crossing of fa and no
// crossing of fb falls at the same point of L as another, so sorted along L those points alternate
// start, end, start, end, and pairing the 1st with the 2nd, the 3rd with the 4th and so on gives
// exactly the pieces of L inside both faces. An edge of a body lies on two faces, so one crossing is an
// end of the walk on two face pairs at once: each of the two faces on either side of its edge, paired
// with the crossed face. Step 1 below adds each crossing to both of those pairs.
//
// Why the ends are crossing positions. A segment's ends are stored as positions in the crossing list,
// never as points computed here. The two faces sharing a segment must agree on its ends by id, or the
// intersection edges they each build from their own face's segments would be two nearly identical edges
// instead of one — the exactness rule in docs/algorithms/booleans.md ("Exactness"). The crossing point
// also keeps the single rounding `boolean_points` did for it; recomputing it from the line and the edge
// would round it a second way.
//
// Why d is not normalized. The direction d = cross(na, nb) is used only to order the crossings along L:
// each crossing gets the key dot(p, d), and only the comparison of two keys matters, so its scale is
// irrelevant and normalizing would add a division and a square root to every key. d is exact to negate
// — every component of a cross product is a difference of two products, and both the products and the
// difference change sign exactly — so swapping a and b negates every key exactly and reverses the sort
// order, and no key ever depends on a rounding that the other body's ordering could disagree with.
//
// The degenerate errors. parallel_faces: the pair has crossings although the two planes' normals are
// parallel, so the two planes have no line to walk and there is nothing to order or pair the crossings
// along. same_position: two of the pair's crossings get the same key, which is exactly the coincidence
// the alternating argument above rules out — which of them starts a segment would depend on the order of
// two equal keys. odd_count: the pair has an odd number of crossings, so they do not alternate start and
// end and one entry or exit of one of the two faces is missing. Phase 1 refuses all three rather than
// guessing at an answer (booleans.md, "Phase 1"): the tool bodies overshoot the body being edited, so
// the bracket does not produce them.
//
// The order. The segments come face pair by face pair in ascending (fa.index, fb.index) order — the
// order of the std::map's keys — and within a pair in ascending key order, which is ascending along d.
// That order is part of the result (D-004). An empty crossing list gives no segments and no error.
//
// Cost: O(C log C) for C crossings: one sort per face pair, whose sizes sum to 2C.
//
// Thread safety: reads a, b and crossings only, so concurrent calls on one pair of const bodies are
// safe.
//
// Only <algorithm>, <cstddef>, <cstdint>, <map>, <utility>, <vector>, "cad/math/point3.hpp",
// "cad/math/vec3.hpp", "cad/ops/boolean_points.hpp" and "cad/topo/body.hpp".
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/boolean_points.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// One segment where face fa of a meets face fb of b: from crossing p0 to crossing p1 (positions in the
// crossing list passed to boolean_segments), running along cross(normal of fa's plane, normal of fb's).
struct Segment {
  cad::topo::FaceId fa{};
  cad::topo::FaceId fb{};
  std::uint32_t p0 = 0;
  std::uint32_t p1 = 0;
};

// Why boolean_segments stopped. none on success; the others are configurations phase 1 does not handle,
// reported with the face pair where they were found.
enum class SegmentsError : std::uint8_t {
  none,
  parallel_faces,  // the face pair has crossings but cross(na, nb) is the zero vector
  same_position,   // two crossings of the pair have the same position along the line
  odd_count,       // the pair has an odd number of crossings
};

// On success error == none and segments is the list; otherwise segments is empty and fa, fb are the pair.
struct SegmentsResult {
  SegmentsError error = SegmentsError::none;
  std::vector<Segment> segments;
  cad::topo::FaceId fa{};
  cad::topo::FaceId fb{};
};

namespace detail {

// The faces on either side of edge e of x: {face of the loop of e's coedge, face of the loop of that
// coedge's partner}.
inline std::pair<cad::topo::FaceId, cad::topo::FaceId> edge_faces(const cad::topo::Body& x,
                                                                  cad::topo::EdgeId e) noexcept {
  const cad::topo::CoedgeId c = cad::topo::at(x, e).coedge;
  const cad::topo::FaceId f1 = cad::topo::at(x, cad::topo::at(x, c).loop).face;
  const cad::topo::CoedgeId p = cad::topo::at(x, c).partner;
  const cad::topo::FaceId f2 = cad::topo::at(x, cad::topo::at(x, p).loop).face;
  return std::make_pair(f1, f2);
}

}  // namespace detail

// The segments along which faces of a meet faces of b, from the crossings boolean_points(a, b) found.
// In: a and b, the two bodies whose faces are planar, and crossings, read only. Preconditions: crossings
// is boolean_points(a, b).crossings (or any list of Crossing whose edges and faces are live entities of
// the right bodies); every face named has a plane; every live edge has a partner coedge. Not checked.
// Out: on success error == none and segments holds one Segment per piece of a face pair's line inside
// both faces, in the order given in this file's header comment; fa and fb are left at their default.
// Otherwise segments is empty and error, fa and fb name the face pair where it stopped.
// How:
//   1. Groups: a std::map from the pair (fa.index, fb.index) to a list of crossing positions. For each
//      crossing i in list order, with {f1, f2} = detail::edge_faces(the body of its edge, its edge):
//      which == 0 (edge of a, face of b): append i to the pairs (f1, face) and then (f2, face);
//      which == 1 (edge of b, face of a): append i to (face, f1) and then (face, f2).
//   2. For each pair in ascending (fa.index, fb.index) order (the map's order):
//      a. na = a.planes[at(a, fa).surface.index].normal, nb likewise in b, d = cross(na, nb).
//         If !(dot(d, d) > 0.0): parallel_faces.
//      b. key s_i = dot(point_i - Point3{0, 0, 0}, d) for each crossing i of the pair; sort the pairs
//         (s_i, i) ascending (std::sort of std::pair<double, std::uint32_t>).
//      c. If any two consecutive keys are not strictly increasing (!(s_k < s_k+1)): same_position.
//      d. If the count is odd: odd_count.
//      e. Append Segment{fa, fb, i_0, i_1}, Segment{fa, fb, i_2, i_3}, ... in sorted order.
//   The first error returns at once, with that pair, and an empty segment list.
// Cost and the order are in this file's header comment. Thread safety: reads its arguments only.
inline SegmentsResult boolean_segments(const cad::topo::Body& a, const cad::topo::Body& b,
                                       const std::vector<Crossing>& crossings) {
  SegmentsResult res{};

  // Step 1: group crossing positions by the face pair they are an end of.
  std::map<std::pair<std::uint32_t, std::uint32_t>, std::vector<std::uint32_t>> groups;
  for (std::size_t i = 0; i < crossings.size(); ++i) {
    const Crossing& c = crossings[i];
    const std::uint32_t pos = static_cast<std::uint32_t>(i);
    const cad::topo::Body& x = c.which == 0 ? a : b;
    const std::pair<cad::topo::FaceId, cad::topo::FaceId> ef = detail::edge_faces(x, c.edge);
    if (c.which == 0) {
      groups[std::make_pair(ef.first.index, c.face.index)].push_back(pos);
      groups[std::make_pair(ef.second.index, c.face.index)].push_back(pos);
    } else {
      groups[std::make_pair(c.face.index, ef.first.index)].push_back(pos);
      groups[std::make_pair(c.face.index, ef.second.index)].push_back(pos);
    }
  }

  // Step 2: each pair in turn, sorted along d and paired up.
  for (const std::pair<const std::pair<std::uint32_t, std::uint32_t>, std::vector<std::uint32_t>>& g :
       groups) {
    const cad::topo::FaceId fa = cad::topo::make_handle<cad::topo::FaceTag>(g.first.first);
    const cad::topo::FaceId fb = cad::topo::make_handle<cad::topo::FaceTag>(g.first.second);
    auto stop = [&](SegmentsError err) {
      res.error = err;
      res.fa = fa;
      res.fb = fb;
      res.segments.clear();
      return res;
    };

    const cad::math::Vec3 na = a.planes[cad::topo::at(a, fa).surface.index].normal;
    const cad::math::Vec3 nb = b.planes[cad::topo::at(b, fb).surface.index].normal;
    const cad::math::Vec3 d = cad::math::cross(na, nb);
    if (!(cad::math::dot(d, d) > 0.0)) return stop(SegmentsError::parallel_faces);

    std::vector<std::pair<double, std::uint32_t>> keys;
    keys.reserve(g.second.size());
    for (const std::uint32_t i : g.second) {
      const double s = cad::math::dot(crossings[i].point - cad::math::Point3{0.0, 0.0, 0.0}, d);
      keys.push_back(std::make_pair(s, i));
    }
    std::sort(keys.begin(), keys.end());

    for (std::size_t k = 1; k < keys.size(); ++k) {
      if (!(keys[k - 1].first < keys[k].first)) return stop(SegmentsError::same_position);
    }
    if (keys.size() % 2 != 0) return stop(SegmentsError::odd_count);

    for (std::size_t k = 0; k + 1 < keys.size(); k += 2) {
      res.segments.push_back(Segment{fa, fb, keys[k].second, keys[k + 1].second});
    }
  }
  return res;
}

}  // namespace cad::ops
