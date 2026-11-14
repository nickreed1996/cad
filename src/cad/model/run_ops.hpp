// run_ops.hpp — the op runners: a part being built (PartState) and the first runner, run_face_mill.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/setups.hpp"
#include "cad/naming/face_names.hpp"
#include "cad/naming/split_names.hpp"
#include "cad/ops/boolean.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/roles.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// The part while it is built: the body and names[f], the name of face f (names.size() ==
// body.faces.size()).
struct PartState {
  cad::topo::Body body;
  std::vector<std::string> names;
};

// What an op reads its arguments in: the tree, the part's parameters, the file's unit factor
// (file_units), the part's setups and the body tolerance. The tree is not owned.
struct OpContext {
  const cad::lang::SyntaxTree* tree = nullptr;
  std::span<const Param> params;
  double file_factor = 1.0;
  std::span<const SetupRecord> setups;
  double tol = 1e-6;
};

// Why an op runner stopped. none on success; on failure the state is unchanged.
enum class RunError : std::uint8_t {
  none,
  setup,     // op_setup failed (arg = its error, stmt = its stmt)
  argument,  // an argument failed (arg = its error, stmt and expr = its stmt and expr)
  op,        // the op itself failed (op_error = its error enum as an integer, stmt = the op)
  names,     // carry_names failed (carry = its error, stmt = the op)
  // The five below are for the pocket and hole runners of later tasks; run_face_mill never sets them.
  profile,   // read_rect failed (profile = its error, stmt and expr = its stmt and expr)
  pattern,   // read_grid failed (pattern = its error, stmt and expr = its stmt and expr)
  hole_type, // read_hole_type failed (hole = its error, stmt and expr = its stmt and expr)
  count,     // the pattern's instance count is not the op name's range size (stmt = the pattern)
  recess,    // a recess op failed (op_error = its RecessOpError as an integer, stmt = the op)
};

// Where and why: only the fields the RunError above names are set; the others keep their defaults.
struct RunResult {
  RunError error = RunError::none;
  ArgError arg = ArgError::none;
  ProfileError profile = ProfileError::none;
  PatternError pattern = PatternError::none;
  HoleError hole = HoleError::none;
  std::uint8_t op_error = 0;
  cad::naming::CarryError carry = cad::naming::CarryError::none;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  std::uint32_t instance = 0;  // a patterned op's failing instance index (first + k); 0 otherwise
};

// The state of a fresh stock body (make_stock's): names[f] = "stock." + stock_face_role(f) for each
// face f in order; body moved in.
inline PartState stock_state(cad::topo::Body body) {
  PartState state;
  state.names.reserve(body.faces.size());
  for (std::size_t f = 0; f < body.faces.size(); ++f) {
    std::string name = "stock.";
    name += cad::ops::stock_face_role(static_cast<std::uint32_t>(f));
    state.names.push_back(std::move(name));
  }
  state.body = std::move(body);
  return state;
}

// roles with every non-empty entry r replaced by op_name + "." + r (empty entries stay empty).
inline std::vector<std::string> prefixed(std::string_view op_name, std::vector<std::string> roles) {
  for (std::string& r : roles) {
    if (r.empty())
      continue;
    r.insert(r.begin(), op_name.begin(), op_name.end());
    r.insert(r.begin() + static_cast<std::ptrdiff_t>(op_name.size()), '.');
  }
  return roles;
}

// The names of a boolean op's result: origins[f] = FaceOrigin{source[f].which, source[f].face.index};
// c = carry_names(before.names, origins, tool_names); if c.error != none return c as it is; else
// c.names = split_names(before.names, face_neighbours(before.body), origins, after, c.names,
// face_neighbours(after)) and return c.
inline cad::naming::CarryResult name_boolean_result(const PartState& before, const cad::topo::Body& after,
                                                    std::span<const cad::ops::FaceSource> source,
                                                    std::span<const std::string> tool_names) {
  std::vector<cad::naming::FaceOrigin> origins;
  origins.reserve(source.size());
  for (const cad::ops::FaceSource& s : source) {
    origins.push_back(cad::naming::FaceOrigin{s.which, s.face.index});
  }
  cad::naming::CarryResult c = cad::naming::carry_names(before.names, origins, tool_names);
  if (c.error != cad::naming::CarryError::none)
    return c;
  c.names = cad::naming::split_names(before.names, cad::naming::face_neighbours(before.body), origins,
                                     after, c.names, cad::naming::face_neighbours(after));
  return c;
}

// Run a face_mill op. Steps, the first failure ending the call with the state unchanged:
//   1. s = op_setup(*ctx.tree, op.stmt, ctx.setups); setup unless s.error == none.
//   2. d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor); argument unless none.
//   3. r = cad::ops::face_mill(state.body, ctx.setups[s.index].access, d.mm, ctx.tol); op unless none
//      (op_error = static_cast<std::uint8_t>(r.error)).
//   4. c = name_boolean_result(state, r.body, r.source, prefixed(op.name, face_mill_tool_names(r)));
//      names unless c.error == none.
//   5. state.body = std::move(r.body); state.names = std::move(c.names).
inline RunResult run_face_mill(PartState& state, const OpContext& ctx, const OpRecord& op) {
  const SetupRef s = op_setup(*ctx.tree, op.stmt, ctx.setups);
  RunResult out;
  if (s.error != ArgError::none) {
    out.error = RunError::setup;
    out.arg = s.error;
    out.stmt = s.stmt;
    return out;
  }
  const LengthArg d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor);
  if (d.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = d.error;
    out.stmt = d.stmt;
    out.expr = d.expr;
    return out;
  }
  const cad::ops::FaceMillResult r =
      cad::ops::face_mill(state.body, ctx.setups[s.index].access, d.mm, ctx.tol);
  if (r.error != cad::ops::FaceMillError::none) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(r.error);
    out.stmt = op.stmt;
    return out;
  }
  cad::naming::CarryResult c = name_boolean_result(state, r.body, r.source,
                                                   prefixed(op.name, cad::ops::face_mill_tool_names(r)));
  if (c.error != cad::naming::CarryError::none) {
    out.error = RunError::names;
    out.carry = c.error;
    out.stmt = op.stmt;
    return out;
  }
  state.body = std::move(r.body);
  state.names = std::move(c.names);
  return out;
}

}  // namespace cad::model
