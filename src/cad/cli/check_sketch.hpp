// check_sketch.hpp — the "under-constrained" warnings of a part's sketches (SPEC §4.2.3, D-053). An
// under-constrained sketch is a warning, not an error: `cad check` prints one line per such sketch, in
// file order, naming the coordinates the author can still move.
//   warn op sketch "outline": under-constrained: 1 degree of freedom: d.u
//   warn op sketch "loose": under-constrained: 3 degrees of freedom: a.v, b.u, b.v
// It is not a check and does not change the status; a sketch that is solved fully gets no line.
//
// The steps of under_constrained_lines.
//   1. file_units, collect_params and collect_ops on the part. If any of the three has an error, "":
//      the build reports those.
//   2. an OpContext from them: the tree, the params, the file's unit factor and tol. setups stays
//      empty: a sketch has none.
//   3. for each op of collect_ops in order whose kind is OpKind::sketch and whose pattern is false,
//      solve_op_sketch. No line when the solve fails or nothing is free. Otherwise the line above,
//      with the free coordinates named by free_coordinates_text.
//   4. the lines, "" when there are none.
//
// Why the coordinates and not just a count (D-053): a coordinate is what the author can act on —
// constraining a coordinate that is listed removes a degree of freedom.
// Why a sketch that is refused or does not solve gets no line: the build stops at its error, and a
// degree-of-freedom list of a sketch that has no solution would mean nothing.
// Why a sketch with a range in its name gets no line: the build refuses it (a sketch has no
// instances, run_sketch), so there is no sketch to report on.
// Why tol is an argument: it is the body tolerance, the same one the build uses, so a sketch is solved
// here exactly as the build solved it (solve_op_sketch, D-052).
// Every sketch is looked at, whether another op uses it or not.
//
// Cost: one solve per sketch of the part.
//
// Thread safety: reads the tree and its own arguments and changes nothing, so any number of calls may
// run at the same time.
//
// Includes: <cstddef>, <span>, <string> and the project headers cad/lang/ast.hpp, cad/lang/parser.hpp,
// cad/model/op_list.hpp, cad/model/params.hpp, cad/model/run_ops.hpp, cad/model/run_sketch.hpp,
// cad/model/sketch_points.hpp, cad/model/sketch_solved.hpp, cad/model/units.hpp.
#pragma once

#include <cstddef>
#include <span>
#include <string>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/model/sketch_points.hpp"
#include "cad/model/sketch_solved.hpp"
#include "cad/model/units.hpp"

namespace cad::cli::detail {

// The coordinates in `free` by name, joined by ", ".
// In: points, the sketch's points; free, the free coordinates — column c is points[c / 2].name followed
//   by ".u" when c is even and ".v" when it is odd.
// Out: the names in the order of `free`, "" when free is empty. The order is free's own, whatever it is.
// Precondition: every entry of free is < 2 * points.size(). Not checked.
// Reads its arguments only, so concurrent calls are safe.
inline std::string free_coordinates_text(std::span<const cad::model::SketchPoint> points,
                                         std::span<const std::size_t> free) {
  std::string out;
  for (std::size_t k = 0; k < free.size(); ++k) {
    if (k != 0) out += ", ";
    const std::size_t c = free[k];
    out += points[c / 2].name;
    out += (c % 2 == 0) ? ".u" : ".v";
  }
  return out;
}

// The under-constrained warning lines of the part at statement `part` of `tree`, in the order of the
// steps at the top of this file.
// In: tree, a parsed tree; part, a statement id of it (normally the part statement); tol, the body
//   tolerance, the one the build was given.
// Out: one line per under-constrained, non-patterned `op sketch` of the part that solves, in file
//   order, each ending with '\n'; "" when the part has none or when its units, params or ops do not
//   read. A tolerance that is not usable makes the solve fail, so it gives no line either.
// Cost: one solve per sketch of the part. Reads the tree only, so concurrent calls are safe.
inline std::string under_constrained_lines(const cad::lang::SyntaxTree& tree,
                                           cad::lang::StmtId part, double tol) {
  const cad::model::FileUnits u = cad::model::file_units(tree, part);
  const cad::model::ParamsResult p = cad::model::collect_params(tree, part);
  const cad::model::OpsResult os = cad::model::collect_ops(tree, part);
  if (u.error != cad::model::UnitsError::none || p.error != cad::model::ParamError::none ||
      os.error != cad::model::OpsError::none) {
    return std::string();
  }
  cad::model::OpContext ctx;
  ctx.tree = &tree;
  ctx.params = p.params;
  ctx.file_factor = u.factor;
  ctx.tol = tol;
  std::string out;
  for (const cad::model::OpRecord& op : os.ops) {
    if (op.kind != cad::model::OpKind::sketch || op.pattern) continue;
    const cad::model::SolvedSketch s = cad::model::solve_op_sketch(ctx, op.stmt);
    if (s.error != cad::model::SolvedSketchError::none || s.free.empty()) continue;
    out += "warn op sketch \"";
    out += op.name;
    out += "\": under-constrained: ";
    out += std::to_string(s.free.size());
    out += (s.free.size() == 1) ? " degree of freedom: " : " degrees of freedom: ";
    out += free_coordinates_text(s.points, s.free);
    out += '\n';
  }
  return out;
}

}  // namespace cad::cli::detail
