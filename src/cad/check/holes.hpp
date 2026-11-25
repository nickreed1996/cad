// holes.hpp — hole_results(): the depth-to-diameter limits for drilled, tapped and reamed holes and
// the standard-drill-size check for drilled ones (SPEC §5.4, docs/algorithms/checks.md check 5). A
// drill wanders and cannot clear chips past about ten diameters, so a drilled hole's depth / diameter
// is checked against max_drill_depth_ratio; a tap is far more fragile — past about three times the
// thread's size it breaks in the hole — so a tapped hole's depth is checked against
// max_tap_depth_ratio. Both thresholds come from the RuleSet.
//
//     op hole "mount[1..4]" { type tapped "M5x0.8"; depth 10 }
//
// gives 10 / 5 = 2 against max_tap_depth_ratio 3 — ok — on mount[1].bore, mount[2].bore,
// mount[3].bore and mount[4].bore.
//
// Why one result per op naming all the bores it makes, rather than one per bore: the op is what a
// person changes — they edit its `depth`, not one instance's — and every instance shares it, so four
// identical failures would be four lines saying to change one statement. The entity names still carry
// the instances, because SPEC §0's names are what says which faces the rule fired on.
//
// Why the tapped ratio divides by the thread's major diameter and not the tap drill: the limit is
// about the tap, and a tap's size is its major diameter — that is the number in the thread's name and
// the number the tap's own depth limit is quoted against. The tap drill is what the hole is bored to
// before tapping, so dividing by it would flatter a deep thread by the ratio of the two diameters. The
// note is the thread's name for the same reason: a failure reads "10 deep in M5x0.8", which is what the
// person acts on, whereas a drilled hole has no such attribute and its note is the rule's name.
//
// The ratio uses the op's `depth`. A tapped hole has a separate thread depth on a drawing, but the op
// has only one depth statement and run_hole cuts the tap drill to that depth, so there is no thread
// depth for this to divide yet.
//
// Why a hole this cannot read is skipped rather than reported: an op whose type or depth is unreadable
// cannot be built either, so the build reports it first and a check result on top of that would name
// a part nobody measured. A skipped op produces no result at all.
//
// The size check is SPEC §5.4's "standard thread and drill sizes only" for a drilled hole's diameter,
// against one of two tables. With RuleSet::drills empty the diameter is looked up in standard_drill's
// built-in table; when the project lists the drills it stocks, that list replaces the built-in sizes
// and a diameter that is not one of them fails. The list replaces rather than adds to the built-in
// table because "only the drills we stock" is the point of writing it: if the built-in sizes still
// passed, a shop could never report that a size is not available (D-017). The result carries the
// nearest table size as its `required`, so the report can say what to change the diameter to. How far
// a diameter may be from a table size and still be it is kDrillTol in both cases — standard_drill's own
// tolerance for the built-in table, taken here for the project's.
//
// The tap check is the same rule for a tapped hole's thread, against RuleSet::taps: the project's tap
// table, the full thread names of the taps the shop actually owns. When it is not empty a tapped op gets
// a second result, tap_size, ok when some entry is that thread's name and failing otherwise, its note
// reading "M10x1.25 not in project table" so the report can name the thread (T-268). With the table empty
// there is no tap_size result at all: a part only builds with a thread of the built-in table, so a check
// against nothing could never fail (D-018). The comparison is by full name because that is what a thread
// carries — h.thread->name is the full name even when the op wrote the coarse one, "M5x0.8" for
// `type tapped "M5"` — so the table is written the same way and no name is expanded here. The two tables
// are independent: rules.drills says nothing about which taps exist, and a tapped hole gets no drill_size
// result.
//
// Why a reamed op gets the depth rule and not the size rule: a reamed hole is drilled first and then
// finished with a reamer, so the drill still has to reach the depth the op asks for and
// drill_depth_ratio applies to it with the diameter the op gives. Its drill_size check would be wrong:
// the diameter in the op is the finished size the reamer leaves, not a drill's, so no drill table —
// built-in or the project's — has a size it should match, and a reamed 6.02 would be reported for not
// being a 6.00 drill (D-024).
//
// Cost: O(ops) for the walk. Per hole op: read_hole_type (O(statements in its block), one evaluation
// for a drilled or reamed hole, find_thread's scan of the 21-row table for a tapped one), one
// op_length evaluation for the depth, and one name string per instance. Thread safety: reads tree, ops,
// params and rules and allocates only what it returns, so it is safe to call concurrently on shared
// read-only inputs with one RuleSet each.
//
// Nothing here compares two doubles for equality: each ratio rule is `!(ratio > limit)`, so a ratio
// exactly at the limit passes and a limit is only ever compared with `>`, the built-in-table size rule
// asks standard_drill whether the diameter is a table size, and the project-table size rule compares
// the distance from a listed size with kDrillTol using `<=` — never one diameter with another. The tap
// rule compares no numbers at all: its `ok` is a thread's name against a table entry.
#pragma once

#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/drill_sizes.hpp"
#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/run_hole.hpp"

namespace cad::check {

// The rules of docs/algorithms/checks.md check 5, over the hole ops of a part file: `tree`, `ops`,
// `params` and `file_factor` are the part's syntax tree, its op list, the parameters a value sees and
// the factor of the file's units statement, exactly as run_hole and apply_rules take them, and `rules`
// holds the thresholds to compare against. Lengths are millimetres after op_length and read_hole_type;
// a ratio is a plain number.
//
// For each op of kind hole, in the order of `ops` (any other kind is skipped), appends one result
// naming the bore of each of its instances: rule "drill_depth_ratio" with measured the op's depth
// divided by the diameter read_hole_type gives, required max_drill_depth_ratio and note the rule's
// name, or rule "tap_depth_ratio" with measured the depth divided by the thread's major diameter,
// required max_tap_depth_ratio and note the thread's name. ok is `!(measured > required)`, so a depth
// exactly at the limit passes.
//
// A drilled op then gets a second result, drill_depth_ratio immediately followed by "drill_size",
// naming the same bores: measured the diameter read_hole_type gives, required the nearest size
// standard_drill reports for it, ok when that diameter is a standard size at all, and note "metric",
// "inch" or "not standard" for the series standard_drill named. When rules.drills is not empty the
// project's table applies instead and standard_drill is not called, so a standard size the project does
// not list fails: required the nearest listed size, ok when the diameter is within kDrillTol of it, and
// note "project table" or "not in project table". A tapped op gets no drill_size result: its drill is
// the thread table's tap drill, which the thread fixes. A reamed op gets drill_depth_ratio and then no
// drill_size result: its diameter is the finished size the reamer leaves, so it is not a size any drill
// table lists (D-024).
//
// A tapped op gets a second result of its own when rules.taps is not empty, tap_depth_ratio immediately
// followed by "tap_size", naming the same bores: measured and required both the thread's major diameter —
// a thread is a name and a result carries only two numbers, so the report reads this rule by its note —
// ok when some entry of rules.taps is exactly that thread's full name, and note "<name> in project table"
// or "<name> not in project table". With rules.taps empty no tap_size result is appended.
//
// An op whose `type` or `depth` cannot be read contributes no result, and an op list with no readable
// hole op gives an empty vector.
//
// The division and the comparison are the fixed formula above (D-004): the ratio is built only from
// `/`, so it is bit-identical in every build. Cost and thread safety: see the file header.
inline std::vector<CheckResult> hole_results(const cad::lang::SyntaxTree& tree,
                                             std::span<const cad::model::OpRecord> ops,
                                             std::span<const cad::model::Param> params, double file_factor,
                                             const RuleSet& rules) {
  std::vector<CheckResult> out;
  for (const cad::model::OpRecord& op : ops) {
    if (op.kind != cad::model::OpKind::hole) continue;
    // A hole that cannot be read cannot be built either: the build reports it.
    const cad::model::HoleSpec h = cad::model::read_hole_type(tree, op.stmt, params, file_factor);
    if (h.error != cad::model::HoleError::none) continue;
    const cad::model::LengthArg d = cad::model::op_length(tree, op.stmt, "depth", params, file_factor);
    if (d.error != cad::model::ArgError::none) continue;
    // The bore of every instance the op makes.
    const std::uint32_t n = op.pattern ? (op.last - op.first + 1U) : 1U;
    out.push_back(CheckResult{});
    CheckResult& r = out.back();
    r.entities.reserve(static_cast<std::size_t>(n));
    for (std::uint32_t k = 0; k < n; ++k) {
      r.entities.push_back(cad::model::instance_name(op, k) + ".bore");
    }
    if (h.kind != cad::model::HoleKind::tapped) {
      const double ratio = d.mm / h.drill_diameter;
      r.rule = "drill_depth_ratio";
      r.measured = ratio;
      r.required = rules.max_drill_depth_ratio;
      r.ok = !(ratio > rules.max_drill_depth_ratio);
      r.note = "max_drill_depth_ratio";
      // A reamed op stops here. Its finished diameter is the reamer's, so a drill-size table has no
      // say on it (D-024).
      if (h.kind == cad::model::HoleKind::reamed) continue;
      // The size check goes right after the ratio. The entities are copied out of `r` before the
      // push_back, which may move the vector's storage and leave `r` dangling.
      CheckResult size_res;
      size_res.entities = r.entities;
      size_res.rule = "drill_size";
      size_res.measured = h.drill_diameter;
      if (rules.drills.empty()) {
        const DrillSize ds = standard_drill(h.drill_diameter);
        size_res.required = ds.nearest;
        size_res.ok = (ds.series != DrillSeries::none);
        size_res.note = (ds.series == DrillSeries::metric)
                            ? "metric"
                            : (ds.series == DrillSeries::inch ? "inch" : "not standard");
      } else {
        // The project table replaces the built-in one. The first entry written wins a tie, because
        // the distance must be strictly smaller before the nearest size moves (D-004).
        const double dia = h.drill_diameter;
        double nearest = rules.drills[0];
        double best = std::fabs(dia - nearest);
        for (const double s : rules.drills) {
          const double err = std::fabs(dia - s);
          if (err < best) {
            best = err;
            nearest = s;
          }
        }
        size_res.required = nearest;
        size_res.ok = (best <= kDrillTol);
        size_res.note = size_res.ok ? "project table" : "not in project table";
      }
      out.push_back(std::move(size_res));
      continue;
    }
    const double ratio = d.mm / h.thread->major;
    r.rule = "tap_depth_ratio";
    r.measured = ratio;
    r.required = rules.max_tap_depth_ratio;
    r.ok = !(ratio > rules.max_tap_depth_ratio);
    r.note = std::string(h.thread->name);
    if (rules.taps.empty()) continue;
    // The size check goes right after the ratio. The entities are copied out of `r` before the
    // push_back, which may move the vector's storage and leave `r` dangling.
    CheckResult tap_res;
    tap_res.entities = r.entities;
    tap_res.rule = "tap_size";
    tap_res.measured = h.thread->major;
    tap_res.required = h.thread->major;
    bool listed = false;
    for (const std::string& tap : rules.taps) {
      if (std::string_view(tap) == h.thread->name) {
        listed = true;
        break;
      }
    }
    tap_res.ok = listed;
    tap_res.note = std::string(h.thread->name) + (listed ? " in project table" : " not in project table");
    out.push_back(std::move(tap_res));
  }
  return out;
}

}  // namespace cad::check
