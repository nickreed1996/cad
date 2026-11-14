// corner_rules.hpp — corner_results: the corner rules of docs/algorithms/checks.md check 1 applied to
// the corners internal_corners (T-154) finds, named as CheckResult values (SPEC §5.4 bullets 1 and 2,
// §5.5, §3.1 edge names). First place the check module names a result.
//
// The two rules, for each inside corner of depth h (its extent along the access axis) and radius r:
//   1. corner_radius: the required radius is the radius of the smallest-diameter tool whose reach is at
//      least h; with no tool table, min_tool_diameter / 2. The corner fails when r < required.
//   2. corner_depth_ratio: h / r must be at most max_depth_to_radius.
// Both come straight from the rule table and the tool table of a RuleSet (T-153), so a part's
// `process` block decides what a corner has to satisfy — the same rule set the CLI loads at the three
// precedence levels.
//
// SPEC §5.5's example is one of these results. With the design note's table — "1/4in endmill" 6.35mm
// wide reaching 25mm, "3mm endmill" 3mm wide reaching 12mm — the corner cable_slot.corner[+X+Y]
// (radius 3) deeper than the 3mm tool reaches gives
//
//     {rule "corner_radius", entities {cable_slot.corner[+X+Y]}, measured 3, required 3.175,
//      ok false, note tool "1/4in endmill"}
//
// because the 3mm tool cannot reach that depth, so the smallest tool that can is the 6.35mm one. With
// no tool table the same corner is compared against min_tool_diameter / 2 = 1.5 and passes; the rule
// is what the tool table makes it, which is why the note names where the number came from.
//
// Why a square corner (r = 0) gets no corner_depth_ratio result: it has already failed corner_radius
// for any positive required radius, and h / 0 is infinite — reporting an infinite ratio next to a
// failure that is fully explained by the first rule would add a second number for the one problem.
//
// Why an unreachable corner gets exactly one tool_reach result instead of a corner_radius failure too:
// when no tool reaches depth h there is no required radius to compare r against, so the only true
// statement is the one the result makes — measured h, required the deepest reach in the table, which
// is the number a person raises to fix it. A corner_radius result would report a comparison against a
// radius no tool of the table has.
//
// Why ties keep table order: two tools of the same diameter that both reach pick the first in the
// table, so the note names the same tool whatever level of the rule set it came from. RuleSet keeps a
// replaced tool in its old slot for exactly this (rules.hpp), and a fixed choice is what keeps the
// result list bit-identical across builds (docs/decisions/D-004).
//
// Edge names: SPEC §3.1 names an edge by the two faces it separates (`cable_slot.wall[-Y] &
// cable_slot.wall[+X]`), and those two faces have no inherent order in the body — which one is the
// edge's coedge's face depends on how the body was built. Sorting the two names by byte order fixes the
// order, so the same edge always gets the same pair of names and the diff sees no change when only the
// build order differs (SPEC §3.1.3). A corner is reported by its entities only; this file does not
// build the ` & ` text, which is the text form's job.
//
// Order and cost: results come in internal_corners order — faces by face index, then edges by edge
// index — with up to two results per corner, and the tool table scanned once per corner, so
// O(F + E + C * T) with C the corners and T the tools. Corner detection itself is inside
// internal_corners. Nothing is sorted by address or hashed; only `entities` is sorted, by byte order.
//
// Thread safety: reads b, names and rules and writes nothing into them, so concurrent calls sharing one
// body are safe. Each call allocates its own vectors.
//
// Only <algorithm>, <cstddef>, <span>, <string>, <vector>, cad/check/corners.hpp,
// cad/check/result.hpp, cad/check/rules.hpp, cad/math/vec3.hpp and cad/topo/body.hpp.
#pragma once

#include <algorithm>
#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "cad/check/corners.hpp"
#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::check {

namespace detail {

// The names of corner c: a face corner: {names[c.index]}; an edge corner: the names of the faces of
// the edge's coedge's loop and of its partner's loop, sorted by byte order (std::sort).
inline std::vector<std::string> corner_entities(const cad::topo::Body& b, std::span<const std::string> names,
                                                const Corner& c) {
  std::vector<std::string> out;
  if (!c.edge) {
    if (c.index < names.size()) out.push_back(names[c.index]);
    return out;
  }
  if (c.index >= b.edges.size()) return out;
  const cad::topo::Edge& ed = b.edges[c.index];
  // The face name of one coedge's loop, when the coedge, loop and face all exist.
  const auto push_face = [&](const cad::topo::CoedgeId cid) {
    if (!cid.valid() || cid.index >= b.coedges.size()) return;
    const cad::topo::LoopId lid = b.coedges[cid.index].loop;
    if (!lid.valid() || lid.index >= b.loops.size()) return;
    const cad::topo::FaceId fid = b.loops[lid.index].face;
    if (!fid.valid() || fid.index >= names.size()) return;
    out.push_back(names[fid.index]);
  };
  push_face(ed.coedge);
  if (ed.coedge.valid() && ed.coedge.index < b.coedges.size()) {
    push_face(b.coedges[ed.coedge.index].partner);
  }
  std::sort(out.begin(), out.end());
  return out;
}

}  // namespace detail

// For each corner c of internal_corners(b, access), in order, with E = detail::corner_entities:
//   1. The required radius:
//      - rules.tools empty: required = rules.min_tool_diameter / 2.0, note "min_tool_diameter";
//      - else: among the tools with reach >= c.depth, the one with the smallest diameter (the first in
//        table order among equal diameters): required = its diameter / 2.0, note "tool \"" + name +
//        "\"". If no tool reaches: push {"tool_reach", E, c.depth, the largest reach in the table,
//        false, "no tool reaches"} and go to the next corner.
//   2. Push {"corner_radius", E, c.radius, required, !(c.radius < required), note}.
//   3. If c.radius > 0.0: ratio = c.depth / c.radius; push {"corner_depth_ratio", E, ratio,
//      rules.max_depth_to_radius, !(ratio > rules.max_depth_to_radius), "max_depth_to_radius"}.
// Preconditions: names has one entry per face of b (PartState's invariant).
inline std::vector<CheckResult> corner_results(const cad::topo::Body& b, std::span<const std::string> names,
                                               cad::math::Vec3 access, const RuleSet& rules) {
  std::vector<CheckResult> out;
  const std::vector<Corner> corners = internal_corners(b, access);
  for (const Corner& c : corners) {
    std::vector<std::string> ents = detail::corner_entities(b, names, c);
    double required = 0.0;
    std::string note;
    if (rules.tools.empty()) {
      required = rules.min_tool_diameter / 2.0;
      note = "min_tool_diameter";
    } else {
      const Tool* best = nullptr;
      double max_reach = rules.tools[0].reach;
      for (const Tool& t : rules.tools) {
        if (t.reach > max_reach) max_reach = t.reach;
        if (!(t.reach >= c.depth)) continue;
        if (best == nullptr || t.diameter < best->diameter) best = &t;
      }
      if (best == nullptr) {
        out.push_back(CheckResult{"tool_reach", std::move(ents), c.depth, max_reach, false,
                                  "no tool reaches"});
        continue;
      }
      required = best->diameter / 2.0;
      note = "tool \"" + best->name + "\"";
    }
    out.push_back(CheckResult{"corner_radius", ents, c.radius, required, !(c.radius < required), note});
    if (c.radius > 0.0) {
      const double ratio = c.depth / c.radius;
      out.push_back(CheckResult{"corner_depth_ratio", std::move(ents), ratio, rules.max_depth_to_radius,
                                !(ratio > rules.max_depth_to_radius), "max_depth_to_radius"});
    }
  }
  return out;
}

}  // namespace cad::check
