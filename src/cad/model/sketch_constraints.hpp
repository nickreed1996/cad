// sketch_constraints.hpp — collect_sketch_constraints(): every statement of one sketch block that is
// not a point, a line or a rename, read as a constraint for the solver (SPEC §4.2, D-050, D-051,
// docs/algorithms/sketch.md). The points and lines themselves are read by collect_sketch_points.
//
// A sketch names points with a drawn position, joins some pairs of them with lines, and constrains
// the result:
//
//     op sketch "outline" {
//       point a(0, 0)
//       point b(38, 1)
//       line a b          # e1
//       fix a
//       horizontal e1
//       distance a b 40
//     }
//     -> fixed {p 0, a 0, b 0}; horizontal {p 0, q 1}; distance {p 0, q 1, a 40}
//
// The forms a constraint statement may take. `kind` is the ConstraintKind the statement becomes; a
// line is allowed in place of the two point names only where the table says yes:
//
//     keyword        kind         point names   one line instead?   then a length?
//     "fix"          fixed        1             no                  no
//     "coincident"   coincident   2             no                  no
//     "horizontal"   horizontal   2             yes                 no
//     "vertical"     vertical     2             yes                 no
//     "distance"     distance     2             yes                 yes
//
// The four statements that relate two lines (D-054) name two lines, never points, and keep each
// line's own order of points:
//
//     keyword           kind            two line names   then an angle?
//     "parallel"        parallel        yes              no
//     "perpendicular"   perpendicular   yes              no
//     "equal"           equal           yes              no
//     "angle"           angle           yes              yes
//
// An `arc <from> <to> <center>` statement (D-055) is not a constraint statement, but it is one row.
// It is found in the element list by the statement that declares it, not by its arguments:
//
//     keyword        kind       p        q        s        t        a
//     "arc"          equal      center   from     center   to       mean drawn radius
//
// The two statements of D-055 that touch elements name two elements, never points, and only `radius`
// takes a length. With an element's center c (an arc only) and its two ends p and q, and P the one
// end the two named elements share:
//
//     keyword        kind            p        q       s       t         a
//     "radius"       distance        c        p       0       0         the length
//     "tangent"      perpendicular   p        q       c       P         mean drawn
//     "tangent"      parallel        c        P       c       P         mean drawn
//
// `radius` takes the arc's own center and first end; `tangent` is the perpendicular row for a line
// and an arc — the line's own ends first, whichever of the two was named first — and the parallel row
// for two arcs, about each center.
//
// "point", "line" and "was" are skipped; any other keyword is an error. A statement with one of the
// eleven keywords above that is spelled otherwise is an error too, never a statement to skip. An `arc`
// statement is never skipped: it adds the row in the table above.
//
// Why each rule.
//   * An unknown statement is an error, not skipped: a constraint nobody applies would look applied.
//     `was` is the rename record `cad mv` writes into any op and is not a constraint.
//   * A line name stands for its two points in the line's own order, so `horizontal e1` and
//     `horizontal a b` are the same constraint when e1 is `line a b`.
//   * Where a point is needed a line's name is a wrong form, not an unknown point: a point cannot
//     have such a name (D-051), so the author meant the line.
//   * `fix` holds the point at its drawn position: that is the one use of the drawn coordinates
//     beyond being the solver's start.
//   * A distance must be > 0: zero is `coincident`, and the solver's formula divides by it.
//   * The four two-line constraints relate lines, so they name lines (D-054). A point name where a
//     line is needed is a wrong form, just as a line's name where a point is needed is.
//   * not_a_line: the constraints that may name a line read its direction or its length; an arc has
//     neither in that sense. It is refused by name so the author sees which element is meant. An
//     arc's points are points like any other, so the point forms do not check for it.
//   * Two `line` statements between the same two points are one line for this purpose: the residual
//     would be zero or meaningless whatever the points do (same_line).
//   * a is the mean of the two lines' drawn lengths. It makes each residual a length whose
//     derivatives are of order 1, and it comes from the drawing, which is in the file, so it is
//     reproducible (D-004). One line drawn as a point is fine as long as the other is not; both drawn
//     as points gives no length at all (zero_lines).
//   * D-055: an arc's three points are free; what makes them an arc is that both ends lie on one
//     circle. That is the `equal` between center→from and center→to, so the solver needs no new kind.
//     a is the mean of the two drawn radii, so the row is a length like the others, and both radii
//     drawn as zero gives no length at all (zero_lines) while one zero radius is fine, as for
//     `equal`. The row is attributed to the arc statement, so a sketch that does not solve can name it.
//   * D-055 point 5: the radius of an arc is the distance from its center to an end; the arc's own row
//     (T-387) carries the other end along.
//   * D-055 point 6: a line touches a circle where it is perpendicular to the radius there; two
//     circles touch where their centers and the point are on one line. Both are D-054 rows, so the
//     solver needs nothing new, and either way of touching (smoothly or turning back, outside or
//     inside) satisfies the row: the drawing picks the branch, as for `angle`.
//   * Exactly one shared end: with none the elements do not meet; with two (a line and an arc between
//     the same two points) the point is ambiguous (not_touching).
//   * A line from the center to P is the radius itself: the row would be the same segment twice, which
//     the solver refuses (same_line). Two arcs about one center are one circle: the row would be zero
//     whatever the points do (same_center).
//   * The L of a tangent row is the mean of the two drawn lengths, which makes it a length (D-054).
//   * The angle of `angle` runs counter-clockwise from the first line to the second, modulo 180
//     degrees, so the open range (0, 180deg) says every angle once and 0 is `parallel`. A plain
//     number is refused because the file's unit is a length unit, never an angle (as for `rotate` in
//     an assembly).
//   * cos and sin of the angle are taken here, once, so that the solver's arithmetic stays + - * /
//     (D-004). cos and sin may differ by one unit in the last place across C libraries, which D-004
//     accepts.
//   * D-051: a length starting with a sign joins the name before it (`distance a b -3` is read by
//     the grammar as `distance a (b - 3)`); it arrives here as two arguments and is refused as
//     bad_form.
//   * The points and lines passed in are the ones used; the block's own `point` and `line`
//     statements are not read again.
//   * The same constraint twice is kept twice: the solver converges on redundant constraints.
//
// Units: a length is read like every other length — a plain number is in the file's unit and is
// multiplied by `file_factor`, a number that carries a unit is already millimetres (as_length) — and
// what reaches the constraint is millimetres. An angle must carry an angle unit (`30deg`): evaluate
// returns radians, and what reaches the constraint is cos and sin of that radian value.
//
// What is NOT done here. The `point` and `line` statements are not read (collect_sketch_points);
// the sketch is not solved, so nothing checks that the constraints can all hold or that the points
// and lines they name are enough to place; and a nested block is not searched.
//
// The first failing statement stops the walk: one error, with stmt the statement to fix and expr the
// expression at fault, and both result vectors empty rather than half a constraint list a caller
// might use by accident (D-004).
//
// Cost: O(statements × points) — the block's statements walked once, each point name compared with
// the names passed in, each length or angle evaluated once; it allocates only the result. Reads the
// tree, the points, the lines and `params`, so it is safe to call concurrently on shared read-only
// inputs.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/scalar.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/sketch_points.hpp"
#include "cad/model/units.hpp"
#include "cad/sketch/constraints.hpp"

namespace cad::model {

// Why collect_sketch_constraints stopped. none on success.
enum class SketchConstraintsError : std::uint8_t {
  none,              // 0
  unknown_statement, // 1  the keyword is not a statement of a sketch (expr 0)
  bad_form,          // 2  wrong arguments for the keyword (expr: see the steps)
  unknown_point,     // 3  no point has that name (expr = the name)
  unknown_line,      // 4  no line has that name (expr = the name)
  same_point,        // 5  the same point twice (expr = the second name)
  eval,              // 6  the length did not evaluate (expr = it, eval = evaluate's result)
  not_length,        // 7  the length is not a length (expr = it)
  not_positive,      // 8  the length in mm is not finite and > 0 (expr = it)
  same_line,         // 9  the two lines are the same pair of points (expr = the second line's name)
  not_angle,         // 10 the angle is not an angle: a plain number or a length (expr = it)
  bad_angle,         // 11 the angle in radians is not > 0 and < pi (expr = it)
  zero_lines,        // 12 both lines are drawn with zero length (expr 0)
  not_a_line,        // 13  an arc where a line is needed (expr = the arc's name)
  not_an_arc,        // 14  a line where an arc is needed; for tangent, neither element is an arc
                     //     (expr = the line's name; for tangent the second name)
  not_touching,      // 15  the two elements of a tangent do not share exactly one end (expr = the second)
  same_center,       // 16  two arcs of a tangent about the same center point (expr = the second)
};

// The result of collect_sketch_constraints. On success error == none, constraints and stmts hold one
// entry per constraint statement in file order, stmt 0, expr 0 and eval default. Otherwise error is
// set, both vectors are empty, and stmt and expr say what to fix; for error == eval, eval is what
// evaluate returned.
struct SketchConstraintsResult {
  SketchConstraintsError error = SketchConstraintsError::none;
  std::vector<cad::sketch::Constraint> constraints;  // in file order; empty on error
  std::vector<cad::lang::StmtId> stmts;              // stmts[i] is the statement of constraints[i]
  cad::lang::StmtId stmt = 0;                        // the statement at fault; 0 when none
  cad::lang::ExprId expr = 0;                        // the expression at fault; 0 when none
  EvalResult eval{};                                 // for error == eval; default otherwise
};

// The 0-based index of the line that `name` stands for among line_count lines ("e1" -> 0), or
// line_count itself when there is no such line. A name is_line_name does not accept, a number that
// is 0 ("e0", "e00"), and a number greater than line_count all give line_count; leading zeros are
// ignored, so "e03" is line 3. The number is compared with line_count while it is read, so a very
// long number cannot overflow.
inline std::size_t sketch_line_index(std::string_view name, std::size_t line_count) noexcept {
  if (!is_line_name(name)) return line_count;
  std::size_t v = 0;
  for (std::size_t i = 1; i < name.size(); ++i) {
    v = v * 10u + static_cast<std::size_t>(name[i] - '0');
    if (v > line_count) return line_count;
  }
  if (v == 0) return line_count;
  return v - 1;
}

// The constraints of block `block` (a statement id of `tree`; normally the block of an `op sketch`
// statement), with `points` and `lines` the points and lines of that block as collect_sketch_points
// returns them, `params` the parameters visible to a length and `file_factor` the factor of the
// file's units statement (see as_length). For each id of tree.statements[block].body, in order, with
// s = tree.statements[same id] (direct children only):
//   1. The keyword. "point", "line" and "was" are skipped. "parallel", "perpendicular", "equal" and
//      "angle" are read by the two-line walk below and never reach steps 2 to 8. "radius" and
//      "tangent" are read by their own walks below and never reach steps 2 to 8. An "arc" statement is
//      read here too and never reaches steps 2 to 8: bad_form with expr 0 unless some lines[A] has
//      lines[A].stmt == the statement's id and lines[A].arc — the first such element, found by its
//      statement rather than by counting, so the caller's list is what is used. Then, with the drawn
//      positions in millimetres, ux = points[A.p].mm[0] - points[A.c].mm[0],
//      uy = points[A.p].mm[1] - points[A.c].mm[1], wx = points[A.q].mm[0] - points[A.c].mm[0] and
//      wy = points[A.q].mm[1] - points[A.c].mm[1]: zero_lines with expr 0 unless
//      (sqrt(ux * ux + uy * uy) + sqrt(wx * wx + wy * wy)) / 2.0 > 0.0; that mean is a. The
//      constraint is kind equal, p = A.c, q = A.p, s = A.c, t = A.q, a = that mean, b = c = 0,
//      appended with the statement's id. The arc's form is not checked again here
//      (collect_sketch_points did). Otherwise the keyword decides the kind and how many point names it
//      takes, with a line allowed in place of two names for horizontal, vertical and distance, and a
//      trailing length for distance only (see the table in the file header); any other keyword:
//      unknown_statement with expr 0.
//   2. bad_form with expr 0 if s has a value or a block.
//   3. The number of arguments decides the form. With extra = 1 for distance, else 0:
//        s.args.size() == (point names) + extra: the POINT form;
//        else, if a line is allowed and s.args.size() == 1 + extra: the LINE form;
//        else bad_form with expr 0.
//   4. POINT form. For each point name in order (k = 0, then 1), with a = tree.exprs[s.args[k]]:
//      bad_form with expr = s.args[k] unless a is a Name and NOT is_line_name(a.text), then the index
//      of the FIRST points[i] whose name equals a.text, or unknown_point with expr = s.args[k]. The
//      first name is resolved completely before the second is looked at. Two names that give the same
//      index: same_point with expr = s.args[1]. p = the first index, q = the second.
//   5. LINE form. With a = tree.exprs[s.args[0]]: bad_form with expr = s.args[0] unless a is a Name
//      and is_line_name(a.text); with i = sketch_line_index(a.text, lines.size()), unknown_line with
//      expr = s.args[0] when i == lines.size(), then not_a_line with expr = s.args[0] when
//      lines[i].arc. p = lines[i].p, q = lines[i].q.
//   6. The constraint: the kind, p and q from step 4 or 5, a = 0, b = 0. For fixed: q = 0,
//      a = points[p].mm[0], b = points[p].mm[1] — the point stays where it was drawn.
//   7. The length (distance only), e = the last argument, in millimetres: eval with expr = e and
//      eval = r when r = evaluate(tree.exprs, e, params) is an error; not_length with expr = e when
//      as_length(r.q, file_factor) is an error; not_positive with expr = e when its mm is not finite
//      or not > 0. Then a = that length.
//   8. Append the constraint and the statement id.
// The two-line walk, for "parallel", "perpendicular", "equal" and "angle", in the order below (the
// first failure of A to G stops the walk like the steps above). Fields a constraint does not use stay
// 0, so b and c are 0 for the three keywords without an angle:
//   A. bad_form with expr 0 if s has a value or a block.
//   B. bad_form with expr 0 unless s.args.size() is 3 for "angle" and 2 for the other three.
//   C. For k = 0, then 1, with a = tree.exprs[s.args[k]]: bad_form with expr = s.args[k] unless a is a
//      Name and is_line_name(a.text); with i_k = sketch_line_index(a.text, lines.size()), unknown_line
//      with expr = s.args[k] when i_k == lines.size(), then not_a_line with expr = s.args[k] when
//      lines[i_k].arc. The first line is resolved before the second is looked at, so an arc named
//      twice is not_a_line, not same_line. L1 = lines[i_0], L2 = lines[i_1].
//   D. same_line with expr = s.args[1] when L1.p == L2.p and L1.q == L2.q, or L1.p == L2.q and
//      L1.q == L2.p.
//   E. The constraint: the kind from the keyword, p = L1.p, q = L1.q, s = L2.p, t = L2.q.
//   F. "angle" only, with e = s.args[2]: eval with expr = e and eval = r when
//      r = evaluate(tree.exprs, e, params) is an error; not_angle with expr = e unless
//      r.q.dim == Dim{0, 1}; with th = r.q.value, bad_angle with expr = e unless th > 0.0 and
//      th < cad::math::kPi (180deg evaluates to the double nearest pi); then b = cos(th), c = sin(th).
//   G. With dx and dy the difference of the drawn positions in millimetres of the two points of a
//      line, in that line's own order, a = (hypot of the first + hypot of the second) / 2.0, where
//      hypot = sqrt(dx * dx + dy * dy) — the mean of the two drawn lengths. zero_lines with expr 0
//      unless that mean is > 0.0.
//   H. Append the constraint and the statement id.
// The "radius" walk, for `radius <arc> <length>`, in the order below:
//   1. bad_form with expr 0 if s has a value or a block, or s.args.size() != 2.
//   2. With a = tree.exprs[s.args[0]]: bad_form with expr = s.args[0] unless a is a Name and
//      is_line_name(a.text); with i = sketch_line_index(a.text, lines.size()), unknown_line with
//      expr = s.args[0] when i == lines.size(), then not_an_arc with expr = s.args[0] unless
//      lines[i].arc.
//   3. The length, e = s.args[1], in millimetres exactly as step 7 reads a distance's: eval with
//      expr = e and eval = r when r = evaluate(tree.exprs, e, params) is an error; not_length with
//      expr = e when as_length(r.q, file_factor) is an error; not_positive with expr = e when its mm
//      is not finite or not > 0.
//   4. The constraint: kind distance, p = lines[i].c, q = lines[i].p, a = the length in mm, b = c = 0,
//      appended with the statement's id.
// The "tangent" walk, for `tangent <element> <element>`, in the order below. A name that is not a line
// name or names no element fails as it does in the two-line walk (bad_form, then unknown_line, both
// with expr = that name), but an arc is never refused there:
//   1. bad_form with expr 0 if s has a value or a block, or s.args.size() != 2.
//   2. For k = 0, then 1, with a = tree.exprs[s.args[k]]: bad_form with expr = s.args[k] unless a is a
//      Name and is_line_name(a.text); with i_k = sketch_line_index(a.text, lines.size()), unknown_line
//      with expr = s.args[k] when i_k == lines.size(). The first name is finished before the second is
//      looked at.
//   3. same_line with expr = s.args[1] when i_0 == i_1.
//   4. E0 = lines[i_0], E1 = lines[i_1]. not_an_arc with expr = s.args[1] when neither is an arc.
//   5. The shared ends: the points of {E0.p, E0.q} that are E1.p or E1.q. Unless there is exactly one:
//      not_touching with expr = s.args[1]. P = that point. (An arc's center is not one of its ends.)
//   6. With dist(i, j) = sqrt(dx * dx + dy * dy) over the drawn positions in millimetres:
//      - one line Ln and one arc A, in either order: when the end of Ln that is not P is A.c,
//        same_line with expr = s.args[1] — the line is the arc's own radius. Else kind perpendicular,
//        p = Ln.p, q = Ln.q, s = A.c, t = P (the line first, whichever was named first) and
//        L = (dist(Ln.p, Ln.q) + dist(A.c, P)) / 2.0.
//      - two arcs: same_center with expr = s.args[1] when E0.c == E1.c. Else kind parallel, p = E0.c,
//        q = P, s = E1.c, t = P and L = (dist(E0.c, P) + dist(E1.c, P)) / 2.0.
//   7. zero_lines with expr 0 unless L > 0.0. a = L; b and c stay 0. Append the constraint and the
//      statement's id.
// The first failure stops the walk and returns that error with stmt the id of the statement being
// read, expr as said above, and both vectors empty. After a walk with no failure error is none,
// stmt and expr are 0 and eval is default.
// Precondition: block < tree.statements.size(), and every lines[i].p and lines[i].q is an index into
// points, as is every lines[i].c when lines[i].arc. None is checked here.
// Cost: O(statements × points). Reads its inputs only.
inline SketchConstraintsResult collect_sketch_constraints(
    const cad::lang::SyntaxTree& tree, cad::lang::StmtId block, std::span<const SketchPoint> points,
    std::span<const SketchLine> lines, std::span<const Param> params, double file_factor) {
  SketchConstraintsResult out;
  // A failure returns a fresh result: error, stmt, expr and eval set, both vectors empty.
  const auto fail = [&](SketchConstraintsError e, cad::lang::StmtId id, cad::lang::ExprId x,
                        EvalResult eval_result = {}) {
    return SketchConstraintsResult{e, {}, {}, id, x, eval_result};
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword == "point" || s.keyword == "line" || s.keyword == "was") continue;
    if (s.keyword == "arc") {
      // The arc statement is not a constraint statement, but it is one row: both ends lie on one
      // circle about the center, which is D-054's `equal` between center→from and center→to.
      std::size_t ea = lines.size();
      for (std::size_t i = 0; i < lines.size(); ++i) {
        if (lines[i].stmt == id && lines[i].arc) {
          ea = i;
          break;
        }
      }
      if (ea == lines.size()) return fail(SketchConstraintsError::bad_form, id, 0);
      const SketchLine& al = lines[ea];
      const double ux = points[al.p].mm[0] - points[al.c].mm[0];
      const double uy = points[al.p].mm[1] - points[al.c].mm[1];
      const double wx = points[al.q].mm[0] - points[al.c].mm[0];
      const double wy = points[al.q].mm[1] - points[al.c].mm[1];
      const double radius =
          (std::sqrt(ux * ux + uy * uy) + std::sqrt(wx * wx + wy * wy)) / 2.0;
      if (!(radius > 0.0)) return fail(SketchConstraintsError::zero_lines, id, 0);
      cad::sketch::Constraint con{};
      con.kind = cad::sketch::ConstraintKind::equal;
      con.p = static_cast<std::uint32_t>(al.c);
      con.q = static_cast<std::uint32_t>(al.p);
      con.s = static_cast<std::uint32_t>(al.c);
      con.t = static_cast<std::uint32_t>(al.q);
      con.a = radius;
      out.constraints.push_back(con);
      out.stmts.push_back(id);
      continue;
    }
    // 1: the keyword decides the kind, how many point names, and whether a line or a length fits.
    cad::sketch::ConstraintKind kind = cad::sketch::ConstraintKind::fixed;
    std::size_t names = 0;
    bool line_form_allowed = false;
    bool wants_length = false;
    if (s.keyword == "fix") {
      kind = cad::sketch::ConstraintKind::fixed;
      names = 1;
    } else if (s.keyword == "coincident") {
      kind = cad::sketch::ConstraintKind::coincident;
      names = 2;
    } else if (s.keyword == "horizontal") {
      kind = cad::sketch::ConstraintKind::horizontal;
      names = 2;
      line_form_allowed = true;
    } else if (s.keyword == "vertical") {
      kind = cad::sketch::ConstraintKind::vertical;
      names = 2;
      line_form_allowed = true;
    } else if (s.keyword == "distance") {
      kind = cad::sketch::ConstraintKind::distance;
      names = 2;
      line_form_allowed = true;
      wants_length = true;
    } else if (s.keyword == "parallel" || s.keyword == "perpendicular" || s.keyword == "equal" ||
               s.keyword == "angle") {
      const bool angled = (s.keyword == "angle");
      if (s.has_value || s.has_block) return fail(SketchConstraintsError::bad_form, id, 0);
      if (s.args.size() != (angled ? 3u : 2u)) return fail(SketchConstraintsError::bad_form, id, 0);
      std::size_t li[2] = {0, 0};
      for (std::size_t k = 0; k < 2u; ++k) {
        const cad::lang::ExprId x = s.args[k];
        const cad::lang::Expr& na = tree.exprs[x];
        if (na.kind != cad::lang::ExprKind::Name || !is_line_name(na.text)) {
          return fail(SketchConstraintsError::bad_form, id, x);
        }
        li[k] = sketch_line_index(na.text, lines.size());
        if (li[k] == lines.size()) return fail(SketchConstraintsError::unknown_line, id, x);
        if (lines[li[k]].arc) return fail(SketchConstraintsError::not_a_line, id, x);
      }
      const SketchLine& ln1 = lines[li[0]];
      const SketchLine& ln2 = lines[li[1]];
      if ((ln1.p == ln2.p && ln1.q == ln2.q) || (ln1.p == ln2.q && ln1.q == ln2.p)) {
        return fail(SketchConstraintsError::same_line, id, s.args[1]);
      }
      cad::sketch::ConstraintKind lkind = cad::sketch::ConstraintKind::parallel;
      if (s.keyword == "perpendicular") lkind = cad::sketch::ConstraintKind::perpendicular;
      else if (s.keyword == "equal") lkind = cad::sketch::ConstraintKind::equal;
      else if (angled) lkind = cad::sketch::ConstraintKind::angle;
      cad::sketch::Constraint con{};
      con.kind = lkind;
      con.p = static_cast<std::uint32_t>(ln1.p);
      con.q = static_cast<std::uint32_t>(ln1.q);
      con.s = static_cast<std::uint32_t>(ln2.p);
      con.t = static_cast<std::uint32_t>(ln2.q);
      if (angled) {
        const cad::lang::ExprId x = s.args[2];
        const EvalResult r = evaluate(tree.exprs, x, params);
        if (r.error != EvalError::none) return fail(SketchConstraintsError::eval, id, x, r);
        if (!(r.q.dim == Dim{0, 1})) return fail(SketchConstraintsError::not_angle, id, x);
        const double th = r.q.value;
        if (!(th > 0.0) || !(th < cad::math::kPi)) {
          return fail(SketchConstraintsError::bad_angle, id, x);
        }
        con.b = std::cos(th);
        con.c = std::sin(th);
      }
      const double dx1 = points[ln1.q].mm[0] - points[ln1.p].mm[0];
      const double dy1 = points[ln1.q].mm[1] - points[ln1.p].mm[1];
      const double dx2 = points[ln2.q].mm[0] - points[ln2.p].mm[0];
      const double dy2 = points[ln2.q].mm[1] - points[ln2.p].mm[1];
      const double mean =
          (std::sqrt(dx1 * dx1 + dy1 * dy1) + std::sqrt(dx2 * dx2 + dy2 * dy2)) / 2.0;
      if (!(mean > 0.0)) return fail(SketchConstraintsError::zero_lines, id, 0);
      con.a = mean;
      out.constraints.push_back(con);
      out.stmts.push_back(id);
      continue;
    } else if (s.keyword == "radius") {
      if (s.has_value || s.has_block) return fail(SketchConstraintsError::bad_form, id, 0);
      if (s.args.size() != 2u) return fail(SketchConstraintsError::bad_form, id, 0);
      const cad::lang::ExprId rnx = s.args[0];
      const cad::lang::Expr& rne = tree.exprs[rnx];
      if (rne.kind != cad::lang::ExprKind::Name || !is_line_name(rne.text)) {
        return fail(SketchConstraintsError::bad_form, id, rnx);
      }
      const std::size_t rli = sketch_line_index(rne.text, lines.size());
      if (rli == lines.size()) return fail(SketchConstraintsError::unknown_line, id, rnx);
      if (!lines[rli].arc) return fail(SketchConstraintsError::not_an_arc, id, rnx);
      const cad::lang::ExprId rlx = s.args[1];
      const EvalResult rr = evaluate(tree.exprs, rlx, params);
      if (rr.error != EvalError::none) return fail(SketchConstraintsError::eval, id, rlx, rr);
      const LengthResult rlen = as_length(rr.q, file_factor);
      if (rlen.error != LengthError::none) return fail(SketchConstraintsError::not_length, id, rlx);
      if (!std::isfinite(rlen.mm) || !(rlen.mm > 0.0)) {
        return fail(SketchConstraintsError::not_positive, id, rlx);
      }
      cad::sketch::Constraint con{};
      con.kind = cad::sketch::ConstraintKind::distance;
      con.p = static_cast<std::uint32_t>(lines[rli].c);
      con.q = static_cast<std::uint32_t>(lines[rli].p);
      con.a = rlen.mm;
      out.constraints.push_back(con);
      out.stmts.push_back(id);
      continue;
    } else if (s.keyword == "tangent") {
      if (s.has_value || s.has_block) return fail(SketchConstraintsError::bad_form, id, 0);
      if (s.args.size() != 2u) return fail(SketchConstraintsError::bad_form, id, 0);
      std::size_t tli[2] = {0, 0};
      for (std::size_t k = 0; k < 2u; ++k) {
        const cad::lang::ExprId tnx = s.args[k];
        const cad::lang::Expr& tne = tree.exprs[tnx];
        if (tne.kind != cad::lang::ExprKind::Name || !is_line_name(tne.text)) {
          return fail(SketchConstraintsError::bad_form, id, tnx);
        }
        tli[k] = sketch_line_index(tne.text, lines.size());
        if (tli[k] == lines.size()) return fail(SketchConstraintsError::unknown_line, id, tnx);
      }
      if (tli[0] == tli[1]) return fail(SketchConstraintsError::same_line, id, s.args[1]);
      const SketchLine& el0 = lines[tli[0]];
      const SketchLine& el1 = lines[tli[1]];
      if (!el0.arc && !el1.arc) return fail(SketchConstraintsError::not_an_arc, id, s.args[1]);
      const std::size_t p0 = static_cast<std::size_t>(el0.p);
      const std::size_t q0 = static_cast<std::size_t>(el0.q);
      const std::size_t p1 = static_cast<std::size_t>(el1.p);
      const std::size_t q1 = static_cast<std::size_t>(el1.q);
      std::size_t shared = 0;
      std::size_t joint = 0;
      for (std::size_t k = 0; k < 2u; ++k) {
        const std::size_t end = (k == 0u) ? p0 : q0;
        if (k == 1u && end == p0) continue;
        if (end != p1 && end != q1) continue;
        ++shared;
        joint = end;
      }
      if (shared != 1u) return fail(SketchConstraintsError::not_touching, id, s.args[1]);
      const auto drawn = [&](std::size_t from, std::size_t to) {
        const double dx = points[to].mm[0] - points[from].mm[0];
        const double dy = points[to].mm[1] - points[from].mm[1];
        return std::sqrt(dx * dx + dy * dy);
      };
      cad::sketch::Constraint con{};
      double tlen = 0.0;
      if (el0.arc != el1.arc) {
        const SketchLine& tln = el0.arc ? el1 : el0;
        const SketchLine& tar = el0.arc ? el0 : el1;
        const std::size_t tlp = static_cast<std::size_t>(tln.p);
        const std::size_t tlq = static_cast<std::size_t>(tln.q);
        const std::size_t tac = static_cast<std::size_t>(tar.c);
        if (((tlp == joint) ? tlq : tlp) == tac) {
          return fail(SketchConstraintsError::same_line, id, s.args[1]);
        }
        con.kind = cad::sketch::ConstraintKind::perpendicular;
        con.p = static_cast<std::uint32_t>(tln.p);
        con.q = static_cast<std::uint32_t>(tln.q);
        con.s = static_cast<std::uint32_t>(tar.c);
        con.t = static_cast<std::uint32_t>(joint);
        tlen = (drawn(tlp, tlq) + drawn(tac, joint)) / 2.0;
      } else {
        const std::size_t c0 = static_cast<std::size_t>(el0.c);
        const std::size_t c1 = static_cast<std::size_t>(el1.c);
        if (c0 == c1) return fail(SketchConstraintsError::same_center, id, s.args[1]);
        con.kind = cad::sketch::ConstraintKind::parallel;
        con.p = static_cast<std::uint32_t>(el0.c);
        con.q = static_cast<std::uint32_t>(joint);
        con.s = static_cast<std::uint32_t>(el1.c);
        con.t = static_cast<std::uint32_t>(joint);
        tlen = (drawn(c0, joint) + drawn(c1, joint)) / 2.0;
      }
      if (!(tlen > 0.0)) return fail(SketchConstraintsError::zero_lines, id, 0);
      con.a = tlen;
      out.constraints.push_back(con);
      out.stmts.push_back(id);
      continue;
    } else {
      return fail(SketchConstraintsError::unknown_statement, id, 0);
    }
    // 2 and 3: no value, no block, and one of the two argument counts.
    if (s.has_value || s.has_block) return fail(SketchConstraintsError::bad_form, id, 0);
    const std::size_t extra = wants_length ? 1u : 0u;
    const bool point_form = (s.args.size() == names + extra);
    const bool one_line_form = (!point_form && line_form_allowed && s.args.size() == 1u + extra);
    if (!point_form && !one_line_form) return fail(SketchConstraintsError::bad_form, id, 0);
    cad::sketch::Constraint c{};
    c.kind = kind;
    std::size_t first = 0;
    std::size_t second = 0;
    if (point_form) {
      // 4: both names, the first resolved before the second is looked at.
      for (std::size_t k = 0; k < names; ++k) {
        const cad::lang::ExprId e = s.args[k];
        const cad::lang::Expr& a = tree.exprs[e];
        if (a.kind != cad::lang::ExprKind::Name || is_line_name(a.text)) {
          return fail(SketchConstraintsError::bad_form, id, e);
        }
        std::size_t found = points.size();
        for (std::size_t i = 0; i < points.size(); ++i) {
          if (points[i].name == a.text) {
            found = i;
            break;
          }
        }
        if (found == points.size()) return fail(SketchConstraintsError::unknown_point, id, e);
        if (k == 0) {
          first = found;
        } else {
          second = found;
        }
      }
      if (names == 2 && first == second) {
        return fail(SketchConstraintsError::same_point, id, s.args[1]);
      }
      c.p = static_cast<std::uint32_t>(first);
      c.q = static_cast<std::uint32_t>(second);
    } else {
      // 5: the line's two points, in the line's own order.
      const cad::lang::ExprId e = s.args[0];
      const cad::lang::Expr& a = tree.exprs[e];
      if (a.kind != cad::lang::ExprKind::Name || !is_line_name(a.text)) {
        return fail(SketchConstraintsError::bad_form, id, e);
      }
      const std::size_t i = sketch_line_index(a.text, lines.size());
      if (i == lines.size()) return fail(SketchConstraintsError::unknown_line, id, e);
      if (lines[i].arc) return fail(SketchConstraintsError::not_a_line, id, e);
      first = lines[i].p;
      c.p = static_cast<std::uint32_t>(lines[i].p);
      c.q = static_cast<std::uint32_t>(lines[i].q);
    }
    // 6: fixed holds the point at the position it was drawn.
    if (kind == cad::sketch::ConstraintKind::fixed) {
      c.q = 0;
      c.a = points[first].mm[0];
      c.b = points[first].mm[1];
    }
    // 7: the length of a distance, in millimetres.
    if (wants_length) {
      const cad::lang::ExprId e = s.args.back();
      const EvalResult r = evaluate(tree.exprs, e, params);
      if (r.error != EvalError::none) return fail(SketchConstraintsError::eval, id, e, r);
      const LengthResult len = as_length(r.q, file_factor);
      if (len.error != LengthError::none) return fail(SketchConstraintsError::not_length, id, e);
      if (!std::isfinite(len.mm) || !(len.mm > 0.0)) {
        return fail(SketchConstraintsError::not_positive, id, e);
      }
      c.a = len.mm;
    }
    // 8: keep it.
    out.constraints.push_back(c);
    out.stmts.push_back(id);
  }
  return out;
}

}  // namespace cad::model
