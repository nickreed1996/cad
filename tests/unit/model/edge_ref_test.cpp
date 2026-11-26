// edge_ref_test.cpp — acceptance tests for T-311: resolve_edge and face_ref_text in
// cad/model/edge_ref.hpp (D-027) — the expression `a & b` named as SPEC 3.1 names an edge, looked
// up in a built part.
//
// - face_ref_text: a face reference as the face's name is spelled, without spaces;
// - resolve_edge on SPEC §0's bracket: the edge between two named faces, whichever way round
//   they are written; the faces' indices in the order written;
// - the errors, each with the expression to blame: not an edge reference, an unknown face (the
//   left one first), the same face twice, two faces that share no edge, two that share several.
#include "cad/model/edge_ref.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using E = m::EdgeRefError;

namespace {

// SPEC §0's bracket with two drilled holes: 19 faces.
m::PartState bracket() {
  const std::string src = "part \"bracket\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                          "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                          "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
                          "    depth 8\n    corner_radius 3\n  }\n"
                          "  op hole \"mount[1..2]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 1))\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  m::PartState empty;
  if (!l::parse_file(l::tokenize(src), tree, d)) return empty;
  m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
  return b.error == m::BuildError::none ? b.state : empty;
}

// The expression after the keyword of the one-statement source `x <expr>`.
struct Ref {
  l::SyntaxTree tree;
  l::ExprId id = 0;
  bool ok = false;
};
Ref ref(std::string_view expr) {
  Ref r;
  std::vector<l::Diagnostic> d;
  r.ok = l::parse_file(l::tokenize("x " + std::string(expr)), r.tree, d) && r.tree.statements[r.tree.root].args.size() == 1u;
  if (r.ok) r.id = r.tree.statements[r.tree.root].args[0];
  return r;
}

std::string text(std::string_view expr) {
  const Ref r = ref(expr);
  return r.ok ? m::face_ref_text(r.tree.exprs, r.id) : "!";
}

std::uint32_t face(const m::PartState& s, std::string_view name) {
  return static_cast<std::uint32_t>(std::find(s.names.begin(), s.names.end(), name) - s.names.begin());
}

// The two faces either side of edge e, smaller index first.
std::pair<std::uint32_t, std::uint32_t> sides(const t::Body& b, t::EdgeId e) {
  const t::CoedgeId c = t::at(b, e).coedge;
  const std::uint32_t fa = t::at(b, t::at(b, c).loop).face.index;
  const std::uint32_t fb = t::at(b, t::at(b, t::at(b, c).partner).loop).face.index;
  return {std::min(fa, fb), std::max(fa, fb)};
}

// resolve_edge of `expr` found the one edge between faces `a` and `b`, reported in that order.
bool finds(const m::PartState& s, std::string_view expr, std::string_view a, std::string_view b) {
  const Ref r = ref(expr);
  if (!r.ok) return false;
  const m::EdgeRef e = m::resolve_edge(r.tree.exprs, r.id, s.names, s.body);
  const std::uint32_t fa = face(s, a), fb = face(s, b);
  return e.error == E::none && e.expr == r.id && e.face_a == fa && e.face_b == fb && e.edge.valid() &&
         t::at(s.body, e.edge).alive && sides(s.body, e.edge) == std::make_pair(std::min(fa, fb), std::max(fa, fb));
}

// resolve_edge of `expr` failed with `err`, blaming the sub-expression whose text is `blamed`
// (the whole reference when `blamed` is empty), and found no edge.
bool fails(const m::PartState& s, std::string_view expr, E err, std::string_view blamed = "") {
  const Ref r = ref(expr);
  if (!r.ok) return false;
  const m::EdgeRef e = m::resolve_edge(r.tree.exprs, r.id, s.names, s.body);
  const bool at = blamed.empty() ? e.expr == r.id : (e.expr != r.id && m::face_ref_text(r.tree.exprs, e.expr) == blamed);
  return e.error == err && at && !e.edge.valid() && e.face_a == 0u && e.face_b == 0u;
}

}  // namespace

CAD_TEST(the_text_of_a_face_reference) {
  CAD_CHECK(text("top_face.floor") == "top_face.floor");
  CAD_CHECK(text("mount[3].bore") == "mount[3].bore");
  CAD_CHECK(text("stock.side[-Y]") == "stock.side[-Y]");
  CAD_CHECK(text("cable_slot.wall[+X]") == "cable_slot.wall[+X]");
  // A corner's qualifier parses as an expression (+X + Y); the name has no spaces.
  CAD_CHECK(text("cable_slot.corner[+X+Y]") == "cable_slot.corner[+X+Y]");
  CAD_CHECK(text("cable_slot.corner[ -X - Y ]") == "cable_slot.corner[-X-Y]");
  CAD_CHECK(text("shaft . side [ 2 ]") == "shaft.side[2]");
  CAD_CHECK(text("stock.top") == "stock.top" && text("floor") == "floor");
}

CAD_TEST(edges_of_the_bracket) {
  const m::PartState s = bracket();
  CAD_REQUIRE(s.names.size() == 19u && s.body.faces.size() == 19u);
  // A hole's mouth, its bottom; the pocket's floor and a wall, a wall and a corner, the top and a wall.
  CAD_CHECK(finds(s, "mount[1].bore & top_face.floor", "mount[1].bore", "top_face.floor"));
  CAD_CHECK(finds(s, "mount[2].bore & mount[2].floor", "mount[2].bore", "mount[2].floor"));
  CAD_CHECK(finds(s, "cable_slot.floor & cable_slot.wall[+X]", "cable_slot.floor", "cable_slot.wall[+X]"));
  CAD_CHECK(finds(s, "cable_slot.wall[+X] & cable_slot.corner[+X+Y]", "cable_slot.wall[+X]", "cable_slot.corner[+X+Y]"));
  CAD_CHECK(finds(s, "top_face.floor & cable_slot.corner[-X-Y]", "top_face.floor", "cable_slot.corner[-X-Y]"));
  CAD_CHECK(finds(s, "stock.bottom & stock.side[-Y]", "stock.bottom", "stock.side[-Y]"));
  CAD_CHECK(finds(s, "top_face.floor & stock.side[+X]", "top_face.floor", "stock.side[+X]"));
  // Either way round: the same edge, the faces in the order written.
  CAD_CHECK(finds(s, "top_face.floor & mount[1].bore", "top_face.floor", "mount[1].bore"));
  {
    const Ref a = ref("mount[1].bore & top_face.floor"), b = ref("top_face.floor & mount[1].bore");
    CAD_REQUIRE(a.ok && b.ok);
    const m::EdgeRef ea = m::resolve_edge(a.tree.exprs, a.id, s.names, s.body);
    const m::EdgeRef eb = m::resolve_edge(b.tree.exprs, b.id, s.names, s.body);
    CAD_CHECK(ea.edge == eb.edge && ea.face_a == eb.face_b && ea.face_b == eb.face_a);
  }
  // Spaces in the reference do not matter.
  CAD_CHECK(finds(s, "cable_slot . corner[ +X + Y ]&cable_slot.wall[+Y]", "cable_slot.corner[+X+Y]", "cable_slot.wall[+Y]"));
}

CAD_TEST(the_errors) {
  const m::PartState s = bracket();
  CAD_REQUIRE(s.names.size() == 19u);
  // Not an edge reference: one face, a sum, a number, a call.
  CAD_CHECK(fails(s, "top_face.floor", E::not_edge));
  CAD_CHECK(fails(s, "top_face.floor + mount[1].bore", E::not_edge));
  CAD_CHECK(fails(s, "3", E::not_edge));
  CAD_CHECK(fails(s, "edge(top_face.floor, mount[1].bore)", E::not_edge));
  // An unknown face: the side that is unknown is blamed, the left one first.
  CAD_CHECK(fails(s, "mount[1].bore & top.floor", E::unknown_face, "top.floor"));
  CAD_CHECK(fails(s, "mount[3].bore & top_face.floor", E::unknown_face, "mount[3].bore"));
  CAD_CHECK(fails(s, "nope & nor_this", E::unknown_face, "nope"));
  CAD_CHECK(fails(s, "mount[1].Bore & top_face.floor", E::unknown_face, "mount[1].Bore"));      // case matters
  CAD_CHECK(fails(s, "mount & top_face.floor", E::unknown_face, "mount"));                      // an op is no face
  CAD_CHECK(fails(s, "top_face.floor & 3", E::unknown_face, "3"));
  CAD_CHECK(fails(s, "top_face.floor & mount[1].bore & mount[1].floor", E::unknown_face, "top_face.floor&mount[1].bore"));
  // The same face twice — checked before any edge is looked for.
  CAD_CHECK(fails(s, "mount[1].bore & mount[1].bore", E::same_face));
  // Two faces that do not touch, and two that meet only at a corner point.
  CAD_CHECK(fails(s, "mount[1].bore & mount[2].bore", E::no_edge));
  CAD_CHECK(fails(s, "mount[1].floor & top_face.floor", E::no_edge));
  CAD_CHECK(fails(s, "stock.bottom & top_face.floor", E::no_edge));
  CAD_CHECK(fails(s, "cable_slot.wall[+X] & cable_slot.wall[+Y]", E::no_edge));
}

CAD_TEST(dead_faces_and_several_edges) {
  m::PartState s = bracket();
  CAD_REQUIRE(s.names.size() == 19u);
  {  // a face that is not alive is not found by its name
    m::PartState d = s;
    d.body.faces[face(d, "mount[1].floor")].alive = false;
    CAD_CHECK(fails(d, "mount[1].bore & mount[1].floor", E::unknown_face, "mount[1].floor"));
  }
  {  // an edge that is not alive is not found
    m::PartState d = s;
    const Ref r = ref("mount[1].bore & mount[1].floor");
    CAD_REQUIRE(r.ok);
    const m::EdgeRef live = m::resolve_edge(r.tree.exprs, r.id, d.names, d.body);
    CAD_REQUIRE(live.error == E::none);
    t::at(d.body, live.edge).alive = false;
    CAD_CHECK(fails(d, "mount[1].bore & mount[1].floor", E::no_edge));
  }
  {  // a names list shorter than the body's faces: the faces past it have no name
    m::PartState d = s;
    d.names.resize(15);
    CAD_CHECK(fails(d, "mount[1].bore & top_face.floor", E::unknown_face, "mount[1].bore"));
    CAD_CHECK(finds(d, "cable_slot.floor & cable_slot.wall[+X]", "cable_slot.floor", "cable_slot.wall[+X]"));
  }
  {  // two faces that share two edges: the reference does not say which. The first is reported.
    const Ref r = ref("stock.bottom & stock.side[-Y]");
    CAD_REQUIRE(r.ok);
    const m::EdgeRef one = m::resolve_edge(r.tree.exprs, r.id, s.names, s.body);
    CAD_REQUIRE(one.error == E::none);
    const t::Edge old = t::at(s.body, one.edge);
    const cad::math::Point3 p0 = t::at(s.body, old.v0).point, p1 = t::at(s.body, old.v1).point;
    CAD_REQUIRE(t::semv(s.body, one.edge, cad::math::Point3{(p0.x + p1.x) / 2.0, (p0.y + p1.y) / 2.0, (p0.z + p1.z) / 2.0}).has_value());
    const m::EdgeRef two = m::resolve_edge(r.tree.exprs, r.id, s.names, s.body);
    CAD_CHECK(two.error == E::many_edges && two.expr == r.id && two.edge == one.edge);
    CAD_CHECK(two.face_a == face(s, "stock.bottom") && two.face_b == face(s, "stock.side[-Y]"));
    // Other pairs are not disturbed.
    CAD_CHECK(finds(s, "stock.bottom & stock.side[+X]", "stock.bottom", "stock.side[+X]"));
  }
}
