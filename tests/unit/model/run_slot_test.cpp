// run_slot_test.cpp — acceptance tests for T-316: the runner of `op slot` (cad/model/run_slot.hpp;
// D-028).
//
// The build does not call the runner yet, so the tests run a part's ops themselves: every op with
// run_op, a slot with run_slot.
//
// - a slot is the pocket with the equivalent slot profile: the same names and the same body, along
//   u and along v, either way round, from the top and from a side, in inches, with parameters;
// - what is read, in order: a patterned name, the setup, start, end, width, depth;
// - a slot with no length and a slot at an angle, at the end statement; the tolerance decides;
// - what the cut refuses is `recess`, at the op; a refusal leaves the part as it was.
#include "cad/model/run_slot.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/process.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;
using E = m::SlotError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::PartState state;   // after the last op that ran
  m::PartState before;  // before the op that failed (or the last op)
  m::RunResult run;     // of the op that failed; none when every op ran
  std::size_t op = 0;   // the index of the op that failed
  bool parsed = false;
};

// What build_part does, with run_slot for a slot. `tol` is the context's tolerance.
Built build(const std::string& src, double tol = 1e-6) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d) || b.tree.statements.empty()) return b;
  const m::FileUnits u = m::file_units(b.tree, b.tree.root);
  const m::ParamsResult p = m::collect_params(b.tree, b.tree.root);
  const m::ProcessResult pr = m::read_process(b.tree, b.tree.root, p.params, u.factor);
  const m::SetupsResult su = m::collect_setups(b.tree, b.tree.root);
  const m::OpsResult os = m::collect_ops(b.tree, b.tree.root);
  if (u.error != m::UnitsError::none || p.error != m::ParamError::none || pr.error != m::ProcessError::none ||
      su.error != m::SetupsError::none || os.error != m::OpsError::none || !pr.present)
    return b;
  b.state = m::stock_state(std::move(cad::ops::make_stock(pr.size, 1e-6).body));
  const m::OpContext ctx{&b.tree, p.params, u.factor, su.setups, tol};
  b.parsed = true;
  for (std::size_t i = 0; i < os.ops.size(); ++i) {
    b.before = b.state;
    b.run = os.ops[i].kind == m::OpKind::slot ? m::run_slot(b.state, ctx, os.ops[i]) : m::run_op(b.state, ctx, os.ops[i]);
    if (b.run.error != m::RunError::none) {
      b.op = i;
      return b;
    }
  }
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.run.error == m::RunError::none && b.state.names.size() == b.state.body.faces.size() &&
         cad::topo::check_topology(b.state.body).empty() && cad::topo::check_geometry(b.state.body).empty();
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool same(cad::math::Point3 a, cad::math::Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }
bool same(cad::math::Vec3 a, cad::math::Vec3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

// The two parts are the same: names, counts, every vertex bit for bit, every face's surface.
bool same_part(const m::PartState& a, const m::PartState& b) {
  if (a.names != b.names || a.body.faces.size() != b.body.faces.size() || a.body.edges.size() != b.body.edges.size() ||
      a.body.vertices.size() != b.body.vertices.size() || a.body.planes.size() != b.body.planes.size() ||
      a.body.cylinders.size() != b.body.cylinders.size())
    return false;
  for (std::size_t v = 0; v < a.body.vertices.size(); ++v)
    if (!same(a.body.vertices[v].point, b.body.vertices[v].point)) return false;
  for (std::size_t f = 0; f < a.body.faces.size(); ++f) {
    const cad::topo::Face& fa = a.body.faces[f];
    const cad::topo::Face& fb = b.body.faces[f];
    if (fa.surface.kind != fb.surface.kind || fa.surface.index != fb.surface.index || fa.reversed != fb.reversed) return false;
  }
  for (std::size_t i = 0; i < a.body.planes.size(); ++i)
    if (!same(a.body.planes[i].origin, b.body.planes[i].origin) || !same(a.body.planes[i].normal, b.body.planes[i].normal))
      return false;
  for (std::size_t i = 0; i < a.body.cylinders.size(); ++i)
    if (!same(a.body.cylinders[i].frame.origin, b.body.cylinders[i].frame.origin) ||
        !same(a.body.cylinders[i].radius, b.body.cylinders[i].radius))
      return false;
  return true;
}

// A block 100 x 60 x 20 with setups top (+Z) and front (-Y); `ops` starts at line 6.
std::string part(std::string_view ops, std::string_view units = "mm", std::string_view stock = "100, 60, 20") {
  return "part \"p\" {\n  units " + std::string(units) + "\n  process mill_3axis { stock block(" + std::string(stock) +
         ") }\n  setup top { access +Z }\n  setup front { access -Y }\n" + std::string(ops) + "}\n";
}

// One slot on five lines after its opening line: setup, start, end, width, depth.
std::string slot(std::string_view start, std::string_view end, std::string_view width = "6", std::string_view depth = "8",
                 std::string_view setup = "top") {
  return "  op slot \"cable\" {\n    setup " + std::string(setup) + "\n    start " + std::string(start) + "\n    end " +
         std::string(end) + "\n    width " + std::string(width) + "\n    depth " + std::string(depth) + "\n  }\n";
}

// The pocket with a slot profile of the same name.
std::string pocket(std::string_view center, std::string_view size, std::string_view depth = "8", std::string_view setup = "top") {
  return "  op pocket \"cable\" {\n    setup " + std::string(setup) + "\n    profile slot(center: " + std::string(center) +
         ", size: " + std::string(size) + ")\n    depth " + std::string(depth) + "\n  }\n";
}

// The slot builds and is the pocket.
bool is_pocket(const std::string& slot_src, const std::string& pocket_src) {
  const Built a = build(slot_src);
  const Built b = build(pocket_src);
  return ok(a) && ok(b) && a.state.names.size() == 11u && same_part(a.state, b.state);
}

const l::Statement& at_stmt(const Built& b) { return b.tree.statements[b.run.stmt]; }

// The op failed with `e`, at the statement with `keyword` on `line`, and the part is as it was.
bool fails(const Built& b, m::RunError e, std::string_view keyword, std::uint32_t line) {
  return b.parsed && b.run.error == e && at_stmt(b).keyword == keyword && at_stmt(b).line == line &&
         same_part(b.state, b.before);
}

}  // namespace

CAD_TEST(a_slot_is_the_equivalent_pocket) {
  // along u: 40 between the end centres, 6 wide: the pocket is 46 by 6 about the midpoint
  CAD_CHECK(is_pocket(part(slot("(30, 30)", "(70, 30)")), part(pocket("(50, 30)", "(46, 6)"))));
  {
    const Built b = build(part(slot("(30, 30)", "(70, 30)")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names.size() == 11u && b.state.names[5] == "stock.side[-X]");
    Names made(b.state.names.begin() + 6, b.state.names.end());
    std::size_t floors = 0, walls = 0, ends = 0;
    for (const std::string& n : made) {
      floors += n == "cable.floor";
      walls += n == "cable.wall[+Y]" || n == "cable.wall[-Y]";
      ends += n == "cable.end[+X]" || n == "cable.end[-X]";
    }
    CAD_CHECK(floors == 1u && walls == 2u && ends == 2u);
  }
  // the other way round is the same slot
  CAD_CHECK(is_pocket(part(slot("(70, 30)", "(30, 30)")), part(pocket("(50, 30)", "(46, 6)"))));
  // along v
  CAD_CHECK(is_pocket(part(slot("(20, 10)", "(20, 45)", "4", "3")), part(pocket("(20, 27.5)", "(4, 39)", "3"))));
  CAD_CHECK(is_pocket(part(slot("(20, 45)", "(20, 10)", "4", "3")), part(pocket("(20, 27.5)", "(4, 39)", "3"))));
  // a short slot: the ends' centres 1 apart, 10 wide
  CAD_CHECK(is_pocket(part(slot("(50, 30)", "(51, 30)", "10")), part(pocket("(50.5, 30)", "(11, 10)"))));
  // from the front: u, v are the setup's
  CAD_CHECK(is_pocket(part(slot("(30, 10)", "(70, 10)", "6", "5", "front")), part(pocket("(50, 10)", "(46, 6)", "5", "front"))));
  CAD_CHECK(is_pocket(part(slot("(30, 5)", "(30, 14)", "4", "5", "front")), part(pocket("(30, 9.5)", "(4, 13)", "5", "front"))));
  // the file's unit, and units of their own
  CAD_CHECK(is_pocket(part(slot("(2, 1)", "(4, 1)", "0.5", "0.5"), "in", "6, 2, 1"),
                      part(pocket("(3, 1)", "(2.5, 0.5)", "0.5"), "in", "6, 2, 1")));
  CAD_CHECK(is_pocket(part(slot("(3cm, 30)", "(70, 3cm)", "6mm", "0.8cm")), part(pocket("(50, 30)", "(46, 6)"))));
  // parameters
  CAD_CHECK(is_pocket(part("  param x = 30\n  param w = 6\n" + slot("(x, x)", "(x + 40, x)", "w", "w + 2")),
                      part("  param x = 30\n  param w = 6\n" + pocket("(50, 30)", "(46, 6)"))));
  // after another op: the slot is cut from the milled face
  CAD_CHECK(ok(build(part("  op face_mill \"f\" { setup top; depth 1 }\n" + slot("(30, 30)", "(70, 30)")))));
}

CAD_TEST(what_is_read_in_order) {
  {  // a patterned name: nothing else is looked at
    const Built b = build(part("  op slot \"c[1..2]\" {\n    setup nowhere\n  }\n"));
    CAD_CHECK(fails(b, m::RunError::count, "op", 6));
  }
  {  // the setup, before the points
    const Built b = build(part("  op slot \"c\" {\n    start 1\n  }\n"));
    CAD_CHECK(fails(b, m::RunError::setup, "op", 6) && b.run.arg == m::ArgError::missing);
    const Built c = build(part(slot("1", "2", "0", "0", "side")));
    CAD_CHECK(fails(c, m::RunError::setup, "setup", 7) && c.run.arg == m::ArgError::unknown_setup);
  }
  {  // start, before end
    const Built b = build(part("  op slot \"c\" {\n    setup top\n    end 1\n  }\n"));
    CAD_CHECK(fails(b, m::RunError::argument, "op", 6) && b.run.arg == m::ArgError::missing);
    const Built c = build(part(slot("(1, 2, 3)", "5", "0", "0")));
    CAD_CHECK(fails(c, m::RunError::argument, "start", 8) && c.run.arg == m::ArgError::bad_form && c.run.expr == 0u);
    const Built e = build(part(slot("(1, nope)", "5", "0", "0")));
    CAD_CHECK(fails(e, m::RunError::argument, "start", 8) && e.run.arg == m::ArgError::eval &&
              l::format_expr(e.tree.exprs, e.run.expr) == "nope");
  }
  {  // end, before width
    const Built b = build(part("  op slot \"c\" {\n    setup top\n    start (1, 2)\n    width 0\n  }\n"));
    CAD_CHECK(fails(b, m::RunError::argument, "op", 6) && b.run.arg == m::ArgError::missing);
    const Built c = build(part(slot("(1, 2)", "(3, 45deg)", "0", "0")));
    CAD_CHECK(fails(c, m::RunError::argument, "end", 9) && c.run.arg == m::ArgError::not_length &&
              l::format_expr(c.tree.exprs, c.run.expr) == "45deg");
  }
  {  // width, before depth; depth, before the geometry
    const Built b = build(part(slot("(1, 2)", "(1, 2)", "0", "0")));
    CAD_CHECK(fails(b, m::RunError::argument, "width", 10) && b.run.arg == m::ArgError::not_positive &&
              l::format_expr(b.tree.exprs, b.run.expr) == "0");
    const Built c = build(part(slot("(1, 2)", "(1, 2)", "6", "-1")));
    CAD_CHECK(fails(c, m::RunError::argument, "depth", 11) && c.run.arg == m::ArgError::not_positive);
    const Built e = build(part("  op slot \"c\" {\n    setup top\n    start (1, 2)\n    end (1, 2)\n    depth 2\n  }\n"));
    CAD_CHECK(fails(e, m::RunError::argument, "op", 6) && e.run.arg == m::ArgError::missing);
  }
}

CAD_TEST(no_length_and_skew) {
  {  // the same point twice: that is a hole
    const Built b = build(part(slot("(30, 30)", "(30, 30)")));
    CAD_CHECK(fails(b, m::RunError::op, "end", 9) && b.run.op_error == static_cast<std::uint8_t>(E::no_length) && b.run.expr == 0u);
  }
  {  // at an angle: not built yet
    const Built b = build(part(slot("(30, 20)", "(70, 40)")));
    CAD_CHECK(fails(b, m::RunError::op, "end", 9) && b.run.op_error == static_cast<std::uint8_t>(E::skew));
    const Built c = build(part(slot("(70, 40)", "(30, 20)")));
    CAD_CHECK(fails(c, m::RunError::op, "end", 9) && c.run.op_error == static_cast<std::uint8_t>(E::skew));
  }
  {  // the tolerance decides what "the same" is: a difference of the tolerance or less is none
    const Built b = build(part(slot("(30, 30)", "(30.0005, 29.9995)")), 1e-3);
    CAD_CHECK(fails(b, m::RunError::op, "end", 9) && b.run.op_error == static_cast<std::uint8_t>(E::no_length));
    const Built c = build(part(slot("(30, 30)", "(70, 30.0005)")), 1e-3);
    CAD_CHECK(ok(c));
    const Built e = build(part(slot("(30, 30)", "(70, 30.002)")), 1e-3);
    CAD_CHECK(fails(e, m::RunError::op, "end", 9) && e.run.op_error == static_cast<std::uint8_t>(E::skew));
    const Built f = build(part(slot("(30.002, 30)", "(30, 20)")), 1e-3);
    CAD_CHECK(fails(f, m::RunError::op, "end", 9) && f.run.op_error == static_cast<std::uint8_t>(E::skew));
  }
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::no_length) == 1 && static_cast<int>(E::skew) == 2);
}

CAD_TEST(what_the_cut_refuses) {
  {  // a slot that leaves the face
    const Built b = build(part(slot("(30, 30)", "(99, 30)")));
    CAD_CHECK(fails(b, m::RunError::recess, "op", 6) && b.run.op_error != 0u);
  }
  {  // a slot through the bottom
    const Built b = build(part(slot("(30, 30)", "(70, 30)", "6", "20")));
    CAD_CHECK(fails(b, m::RunError::recess, "op", 6) && b.run.op_error != 0u);
  }
  {  // the second slot runs into the first: the first stays
    const Built b = build(part(slot("(30, 30)", "(70, 30)") + "  op slot \"x\" {\n    setup top\n    start (50, 10)\n"
                                                              "    end (50, 50)\n    width 6\n    depth 4\n  }\n"));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::recess && b.op == 1u && same_part(b.state, b.before) &&
              b.state.names.size() == 11u);
  }
}
