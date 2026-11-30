// build_compact_test.cpp — acceptance tests for T-436: build_part's result holds a compacted part — no
// dead record of any kind, one name per face (cad/model/build.hpp; D-065 point 8).
//
// - SPEC §0's bracket (recesses leave dead bridge edges while they are cut): every record alive, 23
//   faces and 23 names, the names of the faces in order, valid;
// - a part whose last op fails after recesses: the part before that op, compacted the same way, equal
//   to the part built without that op;
// - a part with every op kind that builds on a stock.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace md = cad::model;
namespace t = cad::topo;

namespace {

struct Built {
  l::SyntaxTree tree;
  md::BuildResult r;
  bool parsed = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d);
  if (b.parsed) b.r = md::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

template <class R>
bool all_alive(const std::vector<R>& v) {
  for (const R& r : v)
    if (!r.alive) return false;
  return true;
}

bool compacted(const md::PartState& s) {
  const t::Body& b = s.body;
  return all_alive(b.lumps) && all_alive(b.shells) && all_alive(b.faces) && all_alive(b.loops) &&
         all_alive(b.coedges) && all_alive(b.edges) && all_alive(b.vertices) && s.names.size() == b.faces.size();
}

// SPEC §0's bracket, as examples/bracket.part writes it.
std::string bracket() {
  return "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n"
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
         "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n"
         "    corner_radius 3\n  }\n"
         "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
}

const std::string kHead =
    "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n";
const std::string kRecesses =
    "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
    "  op pocket \"win\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 20))\n    depth 5\n"
    "    corner_radius 3\n  }\n"
    "  op hole \"m[1..2]\" {\n    setup top\n    type drilled\n    diameter 6\n    depth 10\n"
    "    pattern grid(origin: (15, 15), pitch: (70, 1), count: (2, 1))\n  }\n";

}  // namespace

CAD_TEST(the_bracket) {
  const Built b = build(bracket());
  CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::none);
  CAD_CHECK(compacted(b.r.state));
  CAD_CHECK(b.r.state.body.faces.size() == 23u);
  CAD_CHECK(t::check_topology(b.r.state.body).empty() && t::check_geometry(b.r.state.body).empty());
  CAD_CHECK(b.r.state.names[0] == "stock.bottom" && b.r.state.names.back() == "mount[4].floor");
}

CAD_TEST(a_failed_op) {
  const Built whole = build(kHead + kRecesses + "}\n");
  CAD_REQUIRE(whole.parsed && whole.r.error == md::BuildError::none);
  CAD_CHECK(compacted(whole.r.state));
  const Built failed = build(kHead + kRecesses + "  op chamfer \"c\" {\n    edge stock.top & stock.side[-Y]\n    size 1\n  }\n}\n");
  CAD_REQUIRE(failed.parsed && failed.r.error == md::BuildError::op);
  CAD_CHECK(compacted(failed.r.state));
  CAD_CHECK(failed.r.state.names == whole.r.state.names);
  CAD_CHECK(failed.r.state.body.faces.size() == whole.r.state.body.faces.size() &&
            failed.r.state.body.edges.size() == whole.r.state.body.edges.size() &&
            failed.r.state.body.coedges.size() == whole.r.state.body.coedges.size() &&
            failed.r.state.body.vertices.size() == whole.r.state.body.vertices.size());
}

CAD_TEST(many_ops) {
  const Built b = build(kHead + kRecesses +
                        "  op slot \"s\" {\n    setup top\n    start (20, 45)\n    end (80, 45)\n    width 6\n    depth 4\n  }\n"
                        "  op edge_break \"e\" {\n    setup top\n    edge m[1].bore & top_face.floor\n    size 0.5\n  }\n"
                        "}\n");
  CAD_REQUIRE(b.parsed && b.r.error == md::BuildError::none);
  CAD_CHECK(compacted(b.r.state));
  CAD_CHECK(t::check_topology(b.r.state.body).empty() && t::check_geometry(b.r.state.body).empty());
}
