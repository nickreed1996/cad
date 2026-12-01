// build_report.hpp — the one line `cad build` prints when build_part (T-141) fails (SPEC §10), in the
// `name:line:column: error: message` form that cad fmt already uses (cad/cli/fmt.hpp), so an editor or
// a CI log can link the line to the place in the file. The code moved here from cad/cli/build_errors.hpp
// so the C API (rank 8) can share it: see docs/algorithms/c_api.md. cad::cli keeps its names as
// using-declarations.
//
// The place is the most precise one the result carries: the expression the failing step blames, else
// the statement it is in, else the op's own statement. The expression id 0 and the statement id 0 mean
// "none": the root statement and the part name's expression are never an argument's location.
//
// A message is a stage word and then the error_name spellings (T-142, T-143) of the errors the result
// carries: bracket.part:16:5: error: op "cable_slot": argument: not_positive. The op's name is the
// text of its statement's second argument as written in the file (a Name's spelling, a String's
// decoded contents). A patterned op's message ends with the failing instance when the runner set one:
// bracket.part:20:3: error: op "mount[1..4]": recess: placement (instance 3). The words stay words and
// never become readable phrases because a spelling is searchable and stable: a person who sees
// `recess: placement` greps for `placement` and lands on the comment that explains it.
//
// An `edge_break`, `chamfer` or `fillet` op whose edge reference names a side that is no live face ends
// with what the build history says about the name (D-063, SPEC §3.3.2): which op removed it, plus at
// most five candidate names when any live face looks like one, else that no face of that name existed:
// bracket.part:10:10: error: op "c": op: unknown_face: stock.top was removed by op "top_face";
// candidates: top_face.floor. The stage words stay in front, so the line is still found by searching
// for them.
//
// An op failure's detail depends on the op's kind because RunResult carries the failing op's own error
// enum in op_error, an integer: what 3 means differs between the face_mill runner's FaceMillError and
// the pocket runner's PocketError, and only the statement says which kind the op is.
//
// Cost: one pass over the message's parts and a few small concatenations. Thread safety: every
// function reads the tree and the result and allocates only its return value, so separate calls may
// run on separate threads.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/edge_ref.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/error_names.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/recess_op.hpp"

namespace cad::model {

// the body tolerance every command builds with (mm)
inline constexpr double kBuildTolerance = 1e-6;

namespace detail {

// The text of argument i of statement s: tree.exprs[tree.statements[s].args[i]].text, so a Name's
// spelling or a String's decoded contents. Empty when s is not a statement of tree or s's statement has
// no argument i. The text is a view into tree, which must outlive it.
inline std::string_view stmt_arg_text(const cad::lang::SyntaxTree& tree, cad::lang::StmtId s,
                                      std::size_t i) {
  if (s >= tree.statements.size())
    return {};
  const cad::lang::Statement& st = tree.statements[static_cast<std::size_t>(s)];
  if (i >= st.args.size())
    return {};
  return tree.exprs[static_cast<std::size_t>(st.args[i])].text;
}

// The name of a contour op's error value: 0 "none"; 1 "not_block" — the body is not an axis-aligned
// block, so there is no outline to cut around; 2 "solid" — the profile's solid cannot be built, for
// example a corner radius too large for the rectangle; 3 "outside" — the profile reaches or crosses a
// side of the block. "unknown" for any other value.
// It takes an integer because RunResult::op_error is one, and only the op's kind says which enum its
// value is an enumerator of.
inline std::string_view contour_error_name(std::uint8_t e) noexcept {
  switch (e) {
    case 0:
      return "none";
    case 1:
      return "not_block";
    case 2:
      return "solid";
    case 3:
      return "outside";
    default:
      return "unknown";
  }
}

// The name of a revolve op's error value: 0 "none"; 1 "onto_body" — the part already has a body, and a
// revolve starts a part; 2 "too_few" — fewer than four profile points; 3 "bad_point" — a profile
// coordinate is not finite; 4 "off_axis" — the profile does not start and end on the axis;
// 5 "no_length" — its two ends are at the same position along the axis; 6 "taper" — a slanted edge
// (a cone, not built yet); 7 "not_stair" — two radial or two axial edges in a row; 8 "backwards" — an
// edge that goes back along the axis (an undercut); 9 "bad_radius" — a step on the axis or beyond it;
// 10 "solid" — the shaft could not be built from the steps; 11 "no_corner" — a profile point on the line
// through its two neighbours: a point written twice, two radial or two axial edges in a row, or one cone
// written as two (D-023). Every point of a profile must be a corner. "unknown" for any other value.
// The values are fixed: a name added later takes the next value and no older value changes.
// It takes an integer because RunResult::op_error is one, and only the op's kind says which enum its
// value is an enumerator of.
inline std::string_view revolve_error_name(std::uint8_t e) noexcept {
  switch (e) {
    case 0:
      return "none";
    case 1:
      return "onto_body";
    case 2:
      return "too_few";
    case 3:
      return "bad_point";
    case 4:
      return "off_axis";
    case 5:
      return "no_length";
    case 6:
      return "taper";
    case 7:
      return "not_stair";
    case 8:
      return "backwards";
    case 9:
      return "bad_radius";
    case 10:
      return "solid";
    case 11:
      return "no_corner";
    default:
      return "unknown";
  }
}

// The name of an edge_break op's error value: 0 "none"; 1 "not_edge" — the edge statement's argument is
// not `a & b`; 2 "unknown_face" — a side is not the name of a face; 3 "same_face" — both sides name the
// same face; 4 "no_edge" — the two faces do not meet; 5 "many_edges" — they meet in more than one edge;
// 6 "bad_edge" — the edge is neither a full circle nor a straight edge; 7 "bad_size" — the
// size is not greater than the tolerance; 8 "not_rim" — the circle is not between a plane face and a
// coaxial cylinder; 9 "bad_wall" — the cylinder's face has not the shape the cut needs; 10 "concave" —
// an inside corner; 11 "too_big" — the chamfer would use up the wall or the end face; 12 "wrong_side" —
// the setup does not look at the plane face; 13 "blocked" — another face is in the material the chamfer
// removes; 14 "not_planes" — a straight edge whose two faces are not two plane faces; 15 "bad_corner" —
// a straight edge with an end that is not a plain corner of three straight edges. "unknown" for any
// other value.
// The same names serve `op chamfer` (D-033), which never gives 12 "wrong_side".
// The values are fixed: a name added later takes the next value and no older value changes.
// It takes an integer because RunResult::op_error is one, and only the op's kind says which enum its
// value is an enumerator of.
inline std::string_view edge_break_error_name(std::uint8_t e) noexcept {
  switch (e) {
    case 0:
      return "none";
    case 1:
      return "not_edge";
    case 2:
      return "unknown_face";
    case 3:
      return "same_face";
    case 4:
      return "no_edge";
    case 5:
      return "many_edges";
    case 6:
      return "bad_edge";
    case 7:
      return "bad_size";
    case 8:
      return "not_rim";
    case 9:
      return "bad_wall";
    case 10:
      return "concave";
    case 11:
      return "too_big";
    case 12:
      return "wrong_side";
    case 13:
      return "blocked";
    case 14:
      return "not_planes";
    case 15:
      return "bad_corner";
    default:
      return "unknown";
  }
}

// The name of a fillet op's error value: 0 "none"; 1 "not_edge" — the edge statement's argument is not
// `a & b`; 2 "unknown_face" — a side is not the name of a face; 3 "same_face" — both sides name the
// same face; 4 "no_edge" — the two faces do not meet; 5 "many_edges" — they meet in more than one edge;
// 6 "bad_edge" — the edge is not a straight edge; 7 "bad_radius" — the radius is not greater than the
// tolerance; 8 "not_planes" — the edge's two faces are not two plane faces; 9 "not_square" — the two
// faces are not at a right angle; 10 "concave" — an inside corner; 11 "bad_corner" — an end of the edge
// is not a plain corner square to the edge; 12 "too_big" — the radius would use up an end edge;
// 13 "blocked" — another face is in the material the fillet removes. "unknown" for any other value.
// The values are fixed: a name added later takes the next value and no older value changes.
// It takes an integer because RunResult::op_error is one, and only the op's kind says which enum its
// value is an enumerator of.
inline std::string_view fillet_error_name(std::uint8_t e) noexcept {
  switch (e) {
    case 0:
      return "none";
    case 1:
      return "not_edge";
    case 2:
      return "unknown_face";
    case 3:
      return "same_face";
    case 4:
      return "no_edge";
    case 5:
      return "many_edges";
    case 6:
      return "bad_edge";
    case 7:
      return "bad_radius";
    case 8:
      return "not_planes";
    case 9:
      return "not_square";
    case 10:
      return "concave";
    case 11:
      return "bad_corner";
    case 12:
      return "too_big";
    case 13:
      return "blocked";
    default:
      return "unknown";
  }
}

// The name of a sketch op's error value: 0 "none"; 1 "point_form" — a statement of the block is
// neither `point <name>(<u>, <v>)` nor `line <name> <name>`; 2 "reserved_name" — a point named like a
// line (e1, e2, ...); 3 "duplicate_point" — a second point with the same name; 4 "point_eval" — a
// coordinate did not evaluate; 5 "point_not_length" — a coordinate is not a finite length;
// 6 "line_unknown_point" — a line names no point written above it; 7 "line_same_point" — a line from a
// point to itself; 11 "unknown_statement" — a statement that is not a statement of a sketch;
// 12 "constraint_form" — wrong arguments for the constraint; 13 "unknown_point" — a constraint names no
// point; 14 "unknown_line" — a constraint names no line; 15 "same_point" — a constraint names the same
// point twice; 16 "length_eval" — a constraint value did not evaluate. The reader has one `eval` error
// for every constraint value, so an angle that does not evaluate gives this name too;
// 17 "not_length" — a distance is not a length; 18 "not_positive" — a distance is not finite and greater
// than 0; 19 "same_line" — a constraint names the same line twice; 20 "bad_tolerance" — the body
// tolerance is not usable; 21 "not_converged" — the constraints cannot all be met; 22 "not_angle" — an
// angle is not an angle; 23 "bad_angle" — an angle is not strictly between 0 and 180 degrees;
// 24 "zero_lines" — both lines of a constraint are drawn with zero length; 25 "not_a_line" — an arc
// where a line is needed; 26 "not_an_arc" — a line where an arc is needed, or a tangent between two
// lines; 27 "not_touching" — the two elements of a tangent do not share exactly one end;
// 28 "same_center" — a tangent between two arcs about the same center. "unknown" for any other
// value.
// The values are fixed: a name added later takes a free value and no older value changes.
// The gaps (8, 9 and 10) are there because the values are the points reader's numbers (1 to 7), the
// constraints reader's plus 10 (11 to 19), then 20 and 21 for the solve; the constraints reader's 10 to
// 16 take 22 to 28 because 20 and 21 were already taken.
// It takes an integer because RunResult::op_error is one, and only the op's kind says which enum its
// value is an enumerator of.
inline std::string_view sketch_error_name(std::uint8_t e) noexcept {
  switch (e) {
    case 0:
      return "none";
    case 1:
      return "point_form";
    case 2:
      return "reserved_name";
    case 3:
      return "duplicate_point";
    case 4:
      return "point_eval";
    case 5:
      return "point_not_length";
    case 6:
      return "line_unknown_point";
    case 7:
      return "line_same_point";
    case 11:
      return "unknown_statement";
    case 12:
      return "constraint_form";
    case 13:
      return "unknown_point";
    case 14:
      return "unknown_line";
    case 15:
      return "same_point";
    case 16:
      return "length_eval";
    case 17:
      return "not_length";
    case 18:
      return "not_positive";
    case 19:
      return "same_line";
    case 20:
      return "bad_tolerance";
    case 21:
      return "not_converged";
    case 22:
      return "not_angle";
    case 23:
      return "bad_angle";
    case 24:
      return "zero_lines";
    case 25:
      return "not_a_line";
    case 26:
      return "not_an_arc";
    case 27:
      return "not_touching";
    case 28:
      return "same_center";
    default:
      return "unknown";
  }
}

// The name of a slot op's error value: 0 "none"; 1 "no_length" — the `start` and `end` points are the
// same point, which is a hole, not a slot; 2 "skew" — the slot runs along neither profile axis, which is
// not built yet. "unknown" for any other value.
// The values are fixed: a name added later takes the next value and no older value changes.
// It takes an integer because RunResult::op_error is one, and only the op's kind says which enum its
// value is an enumerator of.
inline std::string_view slot_error_name(std::uint8_t e) noexcept {
  switch (e) {
    case 0:
      return "none";
    case 1:
      return "no_length";
    case 2:
      return "skew";
    default:
      return "unknown";
  }
}

// The detail word of a runner's failure r for the op statement `op` — what comes after the stage word in
// an op message, empty when the failure has none:
//   setup, argument: error_name(r.arg);   profile: error_name(r.profile);
//   pattern: error_name(r.pattern);       hole_type: error_name(r.hole);
//   names: error_name(r.carry);           recess: the RecessOpError name of r.op_error;
//   op: by the op's kind, the text of argument 0 of `op`: "face_mill" the FaceMillError name of
//       r.op_error, "pocket" the PocketError name of r.op_error, "extrude" the ExtrudeError name of
//       r.op_error, "contour" the contour_error_name of r.op_error, "revolve" the revolve_error_name of
//       r.op_error, "edge_break" the edge_break_error_name of r.op_error, "slot" the slot_error_name of
//       r.op_error, "chamfer" the edge_break_error_name of r.op_error, "fillet" the fillet_error_name of
//       r.op_error, "sketch" the sketch_error_name of r.op_error, any other kind empty;
//   count, none: empty.
// r.op_error is an integer, so only the kind says which enum its value is an enumerator of.
inline std::string run_detail(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                              const cad::model::RunResult& r) {
  switch (r.error) {
    case cad::model::RunError::setup:
    case cad::model::RunError::argument:
      return std::string(cad::model::error_name(r.arg));
    case cad::model::RunError::profile:
      return std::string(cad::model::error_name(r.profile));
    case cad::model::RunError::pattern:
      return std::string(cad::model::error_name(r.pattern));
    case cad::model::RunError::hole_type:
      return std::string(cad::model::error_name(r.hole));
    case cad::model::RunError::names:
      return std::string(cad::model::error_name(r.carry));
    case cad::model::RunError::recess:
      return std::string(cad::ops::error_name(static_cast<cad::ops::RecessOpError>(r.op_error)));
    case cad::model::RunError::op: {
      const std::string_view kind = stmt_arg_text(tree, op, 0);
      if (kind == "face_mill")
        return std::string(cad::ops::error_name(static_cast<cad::ops::FaceMillError>(r.op_error)));
      if (kind == "pocket")
        return std::string(cad::ops::error_name(static_cast<cad::ops::PocketError>(r.op_error)));
      if (kind == "extrude")
        return std::string(cad::ops::error_name(static_cast<cad::ops::ExtrudeError>(r.op_error)));
      if (kind == "contour")
        return std::string(contour_error_name(r.op_error));
      if (kind == "revolve")
        return std::string(revolve_error_name(r.op_error));
      if (kind == "edge_break" || kind == "chamfer")
        return std::string(edge_break_error_name(r.op_error));
      if (kind == "fillet")
        return std::string(fillet_error_name(r.op_error));
      if (kind == "sketch")
        return std::string(sketch_error_name(r.op_error));
      if (kind == "slot")
        return std::string(slot_error_name(r.op_error));
      return {};
    }
    case cad::model::RunError::count:
    case cad::model::RunError::none:
      break;
  }
  return {};
}

// The tail an op message gets when an `edge_break`, `chamfer` or `fillet` op named a side that names no
// live face — r.run.error == op with r.run.op_error == 2, the runner's unknown_face (SPEC §3.3.2,
// D-063). In: tree, the file's tree; r, the failed build, whose statements are in tree and whose state
// is the part as it was before the failing op. Out:
//   ": " + name + " was removed by op \"" + R + "\"" when some entry of r.removed is named `name` (the
//   first) and R is the text of that entry's statement's second argument; then, when at least one
//   candidate was found, "; candidates: " and at most five candidate names joined by ", ", each once, in
//   face order: first the live faces whose name starts with B followed by '.' or '[' (B is R up to its
//   first '[', all of R when it has none), then the live faces whose role equals the missing name's
//   role. A role is the text after the last '.' of a name; a name with no '.' has none and matches
//   nothing. A live face of r.state is an f below both r.state.names.size() and
//   r.state.body.faces.size() with r.state.body.faces[f].alive.
//   ": no face named " + name when r.removed holds no such entry.
// `name` is face_ref_text(tree.exprs, r.run.expr), the way the runner looked the side up. Face order
// keeps the list the same in every build.
inline std::string removed_face_detail(const cad::lang::SyntaxTree& tree,
                                       const cad::model::BuildResult& r) {
  constexpr std::size_t kMaxCandidates = 5;
  const std::string name = cad::model::face_ref_text(tree.exprs, r.run.expr);
  const cad::model::RemovedFace* entry = nullptr;
  for (const cad::model::RemovedFace& rf : r.removed) {
    if (rf.name == name) {
      entry = &rf;
      break;
    }
  }
  if (entry == nullptr)
    return ": no face named " + name;
  const std::string remover = std::string(stmt_arg_text(tree, entry->stmt, 1));
  std::string out = ": " + name + " was removed by op \"" + remover + "\"";
  const std::string base = remover.substr(0, remover.find('['));
  const std::size_t dot = name.rfind('.');
  const std::string role = dot == std::string::npos ? std::string() : name.substr(dot + 1);
  std::vector<std::string> cand;
  const std::size_t nf = r.state.names.size() < r.state.body.faces.size() ? r.state.names.size()
                                                                         : r.state.body.faces.size();
  const auto listed = [&cand](std::string_view n) {
    for (const std::string& c : cand) {
      if (c == n)
        return true;
    }
    return false;
  };
  for (std::size_t f = 0; f < nf && cand.size() < kMaxCandidates; ++f) {
    if (!r.state.body.faces[f].alive)
      continue;
    const std::string& cname = r.state.names[f];
    if (cname.size() <= base.size() || cname.compare(0, base.size(), base) != 0)
      continue;
    const char next = cname[base.size()];
    if (next != '.' && next != '[')
      continue;
    if (listed(cname))
      continue;
    cand.push_back(cname);
  }
  if (dot != std::string::npos) {
    for (std::size_t f = 0; f < nf && cand.size() < kMaxCandidates; ++f) {
      if (!r.state.body.faces[f].alive)
        continue;
      const std::string& cname = r.state.names[f];
      const std::size_t cdot = cname.rfind('.');
      if (cdot == std::string::npos)
        continue;
      if (cname.compare(cdot + 1, std::string::npos, role) != 0)
        continue;
      if (listed(cname))
        continue;
      cand.push_back(cname);
    }
  }
  if (cand.empty())
    return out;
  out += "; candidates: ";
  for (std::size_t i = 0; i < cand.size(); ++i) {
    if (i != 0)
      out += ", ";
    out += cand[i];
  }
  return out;
}

}  // namespace detail

// The message of a failed build r: no location, no newline, no trailing space. By r.error:
//   units:       "units: " + error_name(r.units)
//   params:      "param: " + error_name(r.params)
//   process:     "process: " + error_name(r.process)
//   no_process:  "no process: the part needs `process mill_3axis { stock block(x, y, z) }`, or an
//                `op extrude` or `op revolve` as its first op" (the first op of the part that makes a
//                shape: sketches before it do not count)
//   setups:      "setup: " + error_name(r.setups)
//   ops:         "op: " + error_name(r.ops)
//   unsupported: "op " + the op's kind + " cannot be built yet"
//   stock:       "stock: " + the StockError name of r.stock
//   op:          "op \"" + the op's name + "\": " + error_name(r.run.error), then ": " + d when
//                d = detail::run_detail(tree, r.stmt, r.run) is not empty, then " (instance " +
//                r.run.instance + ")" when that instance is not 0, then detail::removed_face_detail
//                (tree, r) when the failure is the runner's op error 2 (unknown_face) with r.run.expr
//                not 0 and the op's kind is edge_break, chamfer or fillet
//   statement:   "unknown statement in this op: " + the keyword of tree.statements[r.stmt]
//   part_statement: "unknown statement: " + the keyword of tree.statements[r.stmt]
//   none:        "build: none"
// Precondition: the statements r names are in tree — r came from build_part on this tree.
inline std::string build_message(const cad::lang::SyntaxTree& tree,
                                 const cad::model::BuildResult& r) {
  switch (r.error) {
    case cad::model::BuildError::units:
      return "units: " + std::string(cad::model::error_name(r.units));
    case cad::model::BuildError::params:
      return "param: " + std::string(cad::model::error_name(r.params));
    case cad::model::BuildError::process:
      return "process: " + std::string(cad::model::error_name(r.process));
    case cad::model::BuildError::no_process:
      return "no process: the part needs `process mill_3axis { stock block(x, y, z) }`, or an "
             "`op extrude` or `op revolve` as its first op";
    case cad::model::BuildError::setups:
      return "setup: " + std::string(cad::model::error_name(r.setups));
    case cad::model::BuildError::ops:
      return "op: " + std::string(cad::model::error_name(r.ops));
    case cad::model::BuildError::unsupported:
      return "op " + std::string(detail::stmt_arg_text(tree, r.stmt, 0)) + " cannot be built yet";
    case cad::model::BuildError::stock:
      return "stock: " + std::string(cad::ops::error_name(r.stock));
    case cad::model::BuildError::op: {
      std::string out = "op \"" + std::string(detail::stmt_arg_text(tree, r.stmt, 1)) + "\": " +
                        std::string(cad::model::error_name(r.run.error));
      const std::string d = detail::run_detail(tree, r.stmt, r.run);
      if (!d.empty())
        out += ": " + d;
      if (r.run.instance != 0)
        out += " (instance " + std::to_string(r.run.instance) + ")";
      const std::string_view kind = detail::stmt_arg_text(tree, r.stmt, 0);
      if (r.run.error == cad::model::RunError::op && r.run.op_error == 2 && r.run.expr != 0 &&
          (kind == "edge_break" || kind == "chamfer" || kind == "fillet"))
        out += detail::removed_face_detail(tree, r);
      return out;
    }
    case cad::model::BuildError::statement:
      return "unknown statement in this op: " +
             std::string(tree.statements[static_cast<std::size_t>(r.stmt)].keyword);
    case cad::model::BuildError::part_statement:
      return "unknown statement: " +
             std::string(tree.statements[static_cast<std::size_t>(r.stmt)].keyword);
    case cad::model::BuildError::none:
      break;
  }
  return "build: none";
}

// The line `cad build` prints: name + ":" + line + ":" + column + ": error: " +
// build_message(tree, r) + "\n", the two numbers in decimal. name is passed through as written (a path,
// or "<stdin>"). The place is tree.exprs[x]'s line and column when x is not 0, else tree.statements[s]'s,
// where x = r.expr and s = r.stmt, except for r.error == op, where x = r.run.expr and s = r.run.stmt
// when that is not 0 and r.stmt when it is. Precondition: the expressions and statements r names are in
// tree.
inline std::string build_error_line(const cad::lang::SyntaxTree& tree,
                                    const cad::model::BuildResult& r, std::string_view name) {
  cad::lang::ExprId x = r.expr;
  cad::lang::StmtId s = r.stmt;
  if (r.error == cad::model::BuildError::op) {
    x = r.run.expr;
    if (r.run.stmt != 0)
      s = r.run.stmt;
  }
  std::uint32_t line = 1;
  std::uint32_t column = 1;
  if (x != 0) {
    const cad::lang::Expr& e = tree.exprs[static_cast<std::size_t>(x)];
    line = e.line;
    column = e.column;
  } else {
    const cad::lang::Statement& st = tree.statements[static_cast<std::size_t>(s)];
    line = st.line;
    column = st.column;
  }
  return std::string(name) + ":" + std::to_string(line) + ":" + std::to_string(column) +
         ": error: " + build_message(tree, r) + "\n";
}

}  // namespace cad::model
