// step_brep_walk_test.cpp — acceptance tests for T-444: step_brep_walk in cad/io/step_brep_walk.hpp
// (D-066 points 11, 13, 15, 16, 17).
//
// - our own file: a stock block's six faces, their loops, the edges each used twice, once each way,
//   the vertices, curves and surfaces in file order, the face names;
// - a hand file (a lens with a hole): the outer bound listed second comes first, a bound with
//   orientation .F. lists its coedges backwards and flips them, an edge's same_sense is kept, $ as a
//   name, an escaped name decoded, instances defined out of id order give lists in file order;
// - every error with the instance and entity it names.
#include "cad/io/step_brep_walk.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_parse.hpp"
#include "cad/io/step_part.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
using E = io::StepWalkError;

namespace {

struct Parsed {
  std::string text;
  io::StepData d;
};

void parse(Parsed& p, std::string_view data) {
  p.text = "ISO-10303-21;\nHEADER;\nFILE_NAME('x');\nENDSEC;\nDATA;\n" + std::string(data) +
           "ENDSEC;\nEND-ISO-10303-21;\n";
  p.d = io::parse_step(p.text);
  CAD_CHECK(p.d.error == io::StepParseError::none);
}

// A lens: two planar faces sharing an outer circle split in two arcs (#100, #102) and an inner full
// circle (#101). Face #200 lists its hole first; face #201's outer bound has orientation .F.
const std::string kLens =
    "#1=CARTESIAN_POINT('',(0.,0.,0.));\n"
    "#2=AXIS2_PLACEMENT_3D('',#1,$,$);\n"
    "#92=VERTEX_POINT('',#1);\n"
    "#91=VERTEX_POINT('',#1);\n"
    "#90=VERTEX_POINT('',#1);\n"
    "#112=CIRCLE('',#2,1.);\n"
    "#110=CIRCLE('',#2,5.);\n"
    "#111=SURFACE_CURVE('',#110,(),.CURVE_3D.);\n"
    "#102=EDGE_CURVE('',#92,#90,#111,.T.);\n"
    "#101=EDGE_CURVE('',#91,#91,#112,.F.);\n"
    "#100=EDGE_CURVE('',#90,#92,#110,.T.);\n"
    "#230=ORIENTED_EDGE('',*,*,#100,.T.);\n"
    "#231=ORIENTED_EDGE('',*,*,#102,.T.);\n"
    "#232=ORIENTED_EDGE('',*,*,#101,.T.);\n"
    "#233=ORIENTED_EDGE('',*,*,#100,.T.);\n"
    "#234=ORIENTED_EDGE('',*,*,#102,.T.);\n"
    "#235=ORIENTED_EDGE('',*,*,#101,.F.);\n"
    "#220=EDGE_LOOP('',(#230,#231));\n"
    "#221=EDGE_LOOP('',(#232));\n"
    "#222=EDGE_LOOP('',(#233,#234));\n"
    "#223=EDGE_LOOP('',(#235));\n"
    "#210=FACE_OUTER_BOUND('',#220,.T.);\n"
    "#211=FACE_BOUND('',#221,.T.);\n"
    "#212=FACE_OUTER_BOUND('',#222,.F.);\n"
    "#213=FACE_BOUND('',#223,.T.);\n"
    "#301=PLANE('',#2);\n"
    "#300=PLANE('',#2);\n"
    "#200=ADVANCED_FACE('top \\X2\\00E9\\X0\\',(#211,#210),#300,.T.);\n"
    "#201=ADVANCED_FACE($,(#212,#213),#301,.F.);\n"
    "#400=CLOSED_SHELL('',(#200,#201));\n"
    "#500=MANIFOLD_SOLID_BREP('lens',#400);\n";

// s with `old` (which must occur once) replaced by `with`.
std::string replace_once(std::string s, std::string_view old, std::string_view with) {
  const std::size_t at = s.find(old);
  CAD_CHECK(at != std::string::npos && s.find(old, at + 1) == std::string::npos);
  if (at != std::string::npos) s.replace(at, old.size(), with);
  return s;
}

std::string lens_with(std::string_view old, std::string_view with) { return replace_once(kLens, old, with); }

bool fails(const std::string& data, E e, std::uint64_t instance, std::string_view entity) {
  Parsed p;
  parse(p, data);
  const io::StepBrepWalk w = io::step_brep_walk(p.d);
  return w.error == e && w.instance == instance && w.entity == entity && w.solid == 0u && w.shell == 0u &&
         w.faces.empty() && w.loops.empty() && w.coedges.empty() && w.edges.empty() &&
         w.vertices.empty() && w.curves.empty() && w.surfaces.empty();
}

}  // namespace

CAD_TEST(our_own_file) {
  const cad::ops::StockBuild s = cad::ops::make_stock({40.0, 30.0, 20.0}, 1e-6);
  CAD_REQUIRE(s.error == cad::ops::StockError::none);
  std::vector<std::string> names;
  for (std::size_t f = 0; f < s.body.faces.size(); ++f) names.push_back("f" + std::to_string(f) + "'");
  const io::StepPart p = io::step_part_text(s.body, names, "block", "0.1.0");
  const io::StepData d = io::parse_step(p.text);
  CAD_REQUIRE(d.error == io::StepParseError::none);
  const io::StepBrepWalk w = io::step_brep_walk(d);
  CAD_REQUIRE(w.error == E::none);
  CAD_CHECK(w.instance == 0u && w.entity.empty());
  CAD_CHECK(d.records[d.instances[io::step_find(d, w.solid)].first_record].name == "MANIFOLD_SOLID_BREP");
  CAD_CHECK(d.records[d.instances[io::step_find(d, w.shell)].first_record].name == "CLOSED_SHELL");
  CAD_REQUIRE(w.faces.size() == 6u && w.loops.size() == 6u && w.coedges.size() == 24u);
  CAD_REQUIRE(w.edges.size() == 12u && w.vertices.size() == 8u && w.curves.size() == 12u &&
              w.surfaces.size() == 6u);
  for (std::size_t f = 0; f < 6; ++f) {
    CAD_CHECK(w.faces[f].name == names[f]);
    CAD_CHECK(w.faces[f].first == f && w.faces[f].count == 1u);
    CAD_CHECK(w.loops[f].first == 4 * f && w.loops[f].count == 4u);
  }
  // Each list in file order: instance positions increase.
  auto increasing = [&](const std::vector<std::uint64_t>& ids) {
    for (std::size_t i = 1; i < ids.size(); ++i)
      if (!(io::step_find(d, ids[i - 1]) < io::step_find(d, ids[i]))) return false;
    return true;
  };
  CAD_CHECK(increasing(w.vertices) && increasing(w.curves) && increasing(w.surfaces));
  std::vector<std::uint64_t> edge_ids;
  for (const io::StepWalkEdge& e : w.edges) edge_ids.push_back(e.edge);
  CAD_CHECK(increasing(edge_ids));
  // Every edge used twice, once each way.
  for (const io::StepWalkEdge& e : w.edges) {
    int along = 0, against = 0;
    for (const io::StepWalkCoedge& c : w.coedges)
      if (c.edge == e.edge) (c.along ? along : against) += 1;
    CAD_CHECK(along == 1 && against == 1);
    CAD_CHECK(e.same_sense);
  }
  // A loop is closed: each coedge ends where the next starts.
  for (const io::StepWalkLoop& l : w.loops) {
    for (std::uint32_t k = 0; k < l.count; ++k) {
      const io::StepWalkCoedge& a = w.coedges[l.first + k];
      const io::StepWalkCoedge& b = w.coedges[l.first + (k + 1) % l.count];
      const io::StepWalkEdge* ea = nullptr;
      const io::StepWalkEdge* eb = nullptr;
      for (const io::StepWalkEdge& e : w.edges) {
        if (e.edge == a.edge) ea = &e;
        if (e.edge == b.edge) eb = &e;
      }
      CAD_REQUIRE(ea && eb);
      CAD_CHECK((a.along ? ea->end : ea->start) == (b.along ? eb->start : eb->end));
    }
  }
}

CAD_TEST(lens) {
  Parsed p;
  parse(p, kLens);
  const io::StepBrepWalk w = io::step_brep_walk(p.d);
  CAD_REQUIRE(w.error == E::none);
  CAD_CHECK(w.solid == 500u && w.shell == 400u);
  CAD_REQUIRE(w.faces.size() == 2u);
  CAD_CHECK(w.faces[0].face == 200u && w.faces[0].surface == 300u && w.faces[0].same_sense &&
            w.faces[0].name == "top \xC3\xA9" && w.faces[0].first == 0u && w.faces[0].count == 2u);
  CAD_CHECK(w.faces[1].face == 201u && w.faces[1].surface == 301u && !w.faces[1].same_sense &&
            w.faces[1].name.empty() && w.faces[1].first == 2u && w.faces[1].count == 2u);
  CAD_REQUIRE(w.loops.size() == 4u);
  // Face #200: its outer bound first although listed second.
  CAD_CHECK(w.loops[0].bound == 210u && w.loops[0].loop == 220u && w.loops[0].first == 0u &&
            w.loops[0].count == 2u);
  CAD_CHECK(w.loops[1].bound == 211u && w.loops[1].loop == 221u && w.loops[1].first == 2u &&
            w.loops[1].count == 1u);
  CAD_CHECK(w.loops[2].bound == 212u && w.loops[2].loop == 222u && w.loops[2].first == 3u &&
            w.loops[2].count == 2u);
  CAD_CHECK(w.loops[3].bound == 213u && w.loops[3].loop == 223u && w.loops[3].first == 5u &&
            w.loops[3].count == 1u);
  CAD_REQUIRE(w.coedges.size() == 6u);
  const std::uint64_t oe[6] = {230, 231, 232, 234, 233, 235};  // #212 is .F.: #234 before #233
  const std::uint64_t ed[6] = {100, 102, 101, 102, 100, 101};
  const bool along[6] = {true, true, true, false, false, false};
  for (std::size_t k = 0; k < 6; ++k) {
    CAD_CHECK(w.coedges[k].oriented_edge == oe[k]);
    CAD_CHECK(w.coedges[k].edge == ed[k]);
    CAD_CHECK(w.coedges[k].along == along[k]);
  }
  // Edges, vertices, curves, surfaces: each once, in file order.
  CAD_REQUIRE(w.edges.size() == 3u);
  CAD_CHECK(w.edges[0].edge == 102u && w.edges[0].start == 92u && w.edges[0].end == 90u &&
            w.edges[0].curve == 111u && w.edges[0].same_sense);
  CAD_CHECK(w.edges[1].edge == 101u && w.edges[1].start == 91u && w.edges[1].end == 91u &&
            w.edges[1].curve == 112u && !w.edges[1].same_sense);
  CAD_CHECK(w.edges[2].edge == 100u && w.edges[2].start == 90u && w.edges[2].end == 92u &&
            w.edges[2].curve == 110u && w.edges[2].same_sense);
  CAD_CHECK(w.vertices == (std::vector<std::uint64_t>{92, 91, 90}));
  CAD_CHECK(w.curves == (std::vector<std::uint64_t>{112, 110, 111}));
  CAD_CHECK(w.surfaces == (std::vector<std::uint64_t>{301, 300}));
  // Several bounds and no FACE_OUTER_BOUND: refused.
  Parsed q;
  parse(q, lens_with("#210=FACE_OUTER_BOUND('',#220,.T.);", "#210=FACE_BOUND('',#220,.T.);") );
  CAD_CHECK(io::step_brep_walk(q.d).error == E::bad_bounds);
  Parsed r;
  parse(r, lens_with("#212=FACE_OUTER_BOUND('',#222,.F.);\n", "#212=FACE_BOUND('',#222,.F.);\n") );
  CAD_CHECK(io::step_brep_walk(r.d).error == E::bad_bounds);
}

CAD_TEST(single_bound) {
  // A disc: two faces each bounded by one closed edge, one by FACE_BOUND alone.
  Parsed p;
  parse(p,
        "#1=CARTESIAN_POINT('',(0.,0.,0.));\n"
        "#2=AXIS2_PLACEMENT_3D('',#1,$,$);\n"
        "#3=VERTEX_POINT('',#1);\n"
        "#4=CIRCLE('',#2,1.);\n"
        "#5=EDGE_CURVE('',#3,#3,#4,.T.);\n"
        "#6=ORIENTED_EDGE('',*,*,#5,.T.);\n"
        "#7=ORIENTED_EDGE('',*,*,#5,.F.);\n"
        "#8=EDGE_LOOP('',(#6));\n"
        "#9=EDGE_LOOP('',(#7));\n"
        "#10=FACE_BOUND('',#8,.T.);\n"
        "#11=FACE_OUTER_BOUND('',#9,.T.);\n"
        "#12=PLANE('',#2);\n"
        "#13=ADVANCED_FACE('a',(#10),#12,.T.);\n"
        "#14=ADVANCED_FACE('b',(#11),#12,.F.);\n"
        "#15=CLOSED_SHELL('',(#13,#14));\n"
        "#16=MANIFOLD_SOLID_BREP('',#15);\n");
  const io::StepBrepWalk w = io::step_brep_walk(p.d);
  CAD_REQUIRE(w.error == E::none);
  CAD_REQUIRE(w.faces.size() == 2u && w.loops.size() == 2u && w.coedges.size() == 2u);
  CAD_CHECK(w.loops[0].bound == 10u && w.loops[1].bound == 11u);
  CAD_CHECK(w.coedges[0].along && !w.coedges[1].along);
  CAD_CHECK(w.surfaces == (std::vector<std::uint64_t>{12}));  // shared by both faces, once
  CAD_CHECK(w.vertices == (std::vector<std::uint64_t>{3}));
}

CAD_TEST(errors) {
  // The solid.
  CAD_CHECK(fails(lens_with("#500=MANIFOLD_SOLID_BREP('lens',#400);\n", ""), E::no_solid, 0, ""));
  CAD_CHECK(fails(kLens + "#501=MANIFOLD_SOLID_BREP('two',#400);\n", E::many_solids, 501, "MANIFOLD_SOLID_BREP"));
  CAD_CHECK(fails(kLens + "#501=BREP_WITH_VOIDS('v',#400,());\n", E::many_solids, 501, "BREP_WITH_VOIDS"));
  CAD_CHECK(fails(lens_with("#500=MANIFOLD_SOLID_BREP('lens',#400);", "#500=BREP_WITH_VOIDS('lens',#400,());"),
                  E::wrong_entity, 500, "BREP_WITH_VOIDS"));
  CAD_CHECK(fails(lens_with("#500=MANIFOLD_SOLID_BREP('lens',#400);", "#500=MANIFOLD_SOLID_BREP('lens',(#400));"),
                  E::bad_param, 500, "MANIFOLD_SOLID_BREP"));
  CAD_CHECK(fails(lens_with("#500=MANIFOLD_SOLID_BREP('lens',#400);", "#500=MANIFOLD_SOLID_BREP('lens',#400,$);"),
                  E::bad_param, 500, "MANIFOLD_SOLID_BREP"));
  // The shell.
  CAD_CHECK(fails(lens_with("#400=CLOSED_SHELL(", "#400=OPEN_SHELL("), E::wrong_entity, 400, "OPEN_SHELL"));
  CAD_CHECK(fails(lens_with("#500=MANIFOLD_SOLID_BREP('lens',#400);", "#500=MANIFOLD_SOLID_BREP('lens',#401);\n"
                                                                       "#401=ORIENTED_CLOSED_SHELL('',*,#400,.F.);"),
                  E::wrong_entity, 401, "ORIENTED_CLOSED_SHELL"));
  CAD_CHECK(fails(lens_with("#400=CLOSED_SHELL('',(#200,#201));", "#400=CLOSED_SHELL('',());"),
                  E::bad_param, 400, "CLOSED_SHELL"));
  CAD_CHECK(fails(lens_with("#400=CLOSED_SHELL('',(#200,#201));", "#400=CLOSED_SHELL('',(#200,$));"),
                  E::bad_param, 400, "CLOSED_SHELL"));
  // A face.
  CAD_CHECK(fails(lens_with("#201=ADVANCED_FACE(", "#201=FACE_SURFACE("), E::wrong_entity, 201, "FACE_SURFACE"));
  CAD_CHECK(fails(lens_with("#200=ADVANCED_FACE('top \\X2\\00E9\\X0\\',", "#200=ADVANCED_FACE(7,"),
                  E::bad_param, 200, "ADVANCED_FACE"));
  CAD_CHECK(fails(lens_with("#200=ADVANCED_FACE('top \\X2\\00E9\\X0\\',", "#200=ADVANCED_FACE('\\X2\\D83D\\X0\\',"),
                  E::bad_param, 200, "ADVANCED_FACE"));
  CAD_CHECK(fails(lens_with("#301,.F.);", "#301,.U.);"), E::bad_param, 201, "ADVANCED_FACE"));
  CAD_CHECK(fails(lens_with("#301,.F.);", "(#301),.F.);"), E::bad_param, 201, "ADVANCED_FACE"));
  CAD_CHECK(fails(lens_with("(#212,#213)", "(#212,$)"), E::bad_param, 201, "ADVANCED_FACE"));
  // Its bounds: each a FACE_OUTER_BOUND or FACE_BOUND; one outer, or a single bound.
  CAD_CHECK(fails(lens_with("(#212,#213)", "(#212,#222)"), E::wrong_entity, 222, "EDGE_LOOP"));
  CAD_CHECK(fails(lens_with("#213=FACE_BOUND('',#223,.T.);", "#213=FACE_BOUND('',#223,.T.,$);"),
                  E::bad_param, 213, "FACE_BOUND"));
  CAD_CHECK(fails(lens_with("(#212,#213)", "()"), E::bad_bounds, 201, "ADVANCED_FACE"));
  CAD_CHECK(fails(lens_with("#213=FACE_BOUND(", "#213=FACE_OUTER_BOUND("), E::bad_bounds, 201, "ADVANCED_FACE"));
  CAD_CHECK(fails(lens_with("#211=FACE_BOUND(", "#211=FACE_OUTER_BOUND("), E::bad_bounds, 200, "ADVANCED_FACE"));
  // The first face's errors come before the second's: walk order.
  CAD_CHECK(fails(replace_once(lens_with("#213=FACE_BOUND(", "#213=FACE_OUTER_BOUND("), "#211=FACE_BOUND(",
                               "#211=FACE_OUTER_BOUND("),
                  E::bad_bounds, 200, "ADVANCED_FACE"));
  // A bound's params and its loop.
  CAD_CHECK(fails(lens_with("#213=FACE_BOUND('',#223,.T.);", "#213=FACE_BOUND('',#223,$);"),
                  E::bad_param, 213, "FACE_BOUND"));
  CAD_CHECK(fails(lens_with("#213=FACE_BOUND('',#223,.T.);", "#213=FACE_BOUND('',#224,.T.);\n"
                                                             "#224=VERTEX_LOOP('',#91);"),
                  E::wrong_entity, 224, "VERTEX_LOOP"));
  CAD_CHECK(fails(lens_with("#223=EDGE_LOOP('',(#235));", "#223=EDGE_LOOP('',());"), E::bad_param, 223, "EDGE_LOOP"));
  CAD_CHECK(fails(lens_with("#223=EDGE_LOOP('',(#235));", "#223=EDGE_LOOP('',(#235,7));"), E::bad_param, 223, "EDGE_LOOP"));
  // A .F. bound walks its list backwards: #234's fault is found before #233's.
  CAD_CHECK(fails(replace_once(lens_with("#233=ORIENTED_EDGE('',*,*,#100,.T.);", "#233=ORIENTED_EDGE('',*,*,#1,.T.);"),
                               "#234=ORIENTED_EDGE('',*,*,#102,.T.);", "#234=ORIENTED_EDGE('',*,*,#2,.T.);"),
                  E::wrong_entity, 2, "AXIS2_PLACEMENT_3D"));
  CAD_CHECK(fails(lens_with("#235=ORIENTED_EDGE('',*,*,#101,.F.);", "#235=ORIENTED_EDGE('',*,*,#101,$);"),
                  E::bad_param, 235, "ORIENTED_EDGE"));
  CAD_CHECK(fails(lens_with("#235=ORIENTED_EDGE('',*,*,#101,.F.);", "#235=EDGE_CURVE('',#91,#91,#112,.F.);"),
                  E::wrong_entity, 235, "EDGE_CURVE"));
  // An edge and its vertices.
  CAD_CHECK(fails(lens_with("#101=EDGE_CURVE('',#91,#91,#112,.F.);", "#101=EDGE_CURVE('',#91,#91,#112,$);"),
                  E::bad_param, 101, "EDGE_CURVE"));
  CAD_CHECK(fails(lens_with("#101=EDGE_CURVE('',#91,#91,#112,.F.);", "#101=EDGE_CURVE('',#91,#91,(#112),.F.);"),
                  E::bad_param, 101, "EDGE_CURVE"));
  CAD_CHECK(fails(lens_with("#101=EDGE_CURVE('',#91,#91,#112,.F.);", "#101=EDGE_CURVE('',#91,#1,#112,.F.);"),
                  E::wrong_entity, 1, "CARTESIAN_POINT"));
  CAD_CHECK(fails(lens_with("#91=VERTEX_POINT('',#1);", "#91=VERTEX_POINT('',$);"), E::bad_param, 91, "VERTEX_POINT"));
  CAD_CHECK(fails(lens_with("#91=VERTEX_POINT('',#1);", "#91=(VERTEX_POINT('',#1)X());"), E::wrong_entity, 91, "VERTEX_POINT"));
  // Not manifold: an edge used once or three times; the first in file order is named.
  CAD_CHECK(fails(lens_with("#223=EDGE_LOOP('',(#235));", "#223=EDGE_LOOP('',(#235,#232));"),
                  E::not_manifold, 101, "EDGE_CURVE"));
  CAD_CHECK(fails(lens_with("#222=EDGE_LOOP('',(#233,#234));", "#222=EDGE_LOOP('',(#233,#233));"),
                  E::not_manifold, 102, "EDGE_CURVE"));
  CAD_CHECK(fails(lens_with("#222=EDGE_LOOP('',(#233,#234));", "#222=EDGE_LOOP('',(#234,#234,#233,#233));"),
                  E::not_manifold, 102, "EDGE_CURVE"));
}
