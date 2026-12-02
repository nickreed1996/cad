// step_brep_read_test.cpp — acceptance tests for T-445: step_read_brep in cad/io/step_brep_read.hpp
// (D-066 layer 3).
//
// - round trips: SPEC §0's bracket and a chamfered hole (planes, cylinders, a cone, lines, circles)
//   written by step_part_text, read back, written again: the same file, the same names;
// - the same files rewritten in ways that mean the same solid: every EDGE_CURVE with same_sense .F.
//   and its vertices swapped, every bound with orientation .F. and its loop listed backwards with each
//   ORIENTED_EDGE flipped: the same file comes back; the DATA lines in reverse order: a valid body whose
//   records follow the new file order, and writing it is stable;
// - a hand file in inches with a closed circle edge (t1 = t0 + 2 pi exactly) and an edge with
//   same_sense .F.; an ellipse's parameters;
// - every error: units, walk, geometry, bad_vertex, bad_edge, invalid (a topology defect and a
//   geometry defect, each naming the STEP instance of the record), and an empty result on error.
#include "cad/io/step_brep_read.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/io/step_parse.hpp"
#include "cad/io/step_part.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/topo/validate.hpp"

namespace io = cad::io;
namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using E = io::StepReadError;

namespace {

bool eq(double a, double b) { return !(a < b) && !(a > b); }

const char* const kBracket =
    "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
    "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n    corner_radius 3\n  }\n"
    "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";

const char* const kChamfer =
    "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
    "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
    "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n"
    "  op chamfer \"lead\" {\n    edge m.bore & stock.top\n    size 0.5\n  }\n}\n";

// The STEP file of a part built from source, and its face names.
struct Export {
  std::string text;
  std::vector<std::string> names;
};

Export export_part(const char* src, std::string_view name) {
  Export x;
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> diags;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, diags));
  const m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == m::BuildError::none);
  const io::StepPart p = io::step_part_text(r.state.body, r.state.names, name, "0.1.0");
  CAD_REQUIRE(!p.text.empty());
  x.text = p.text;
  for (std::size_t f = 0; f < r.state.body.faces.size(); ++f)
    if (r.state.body.faces[f].alive) x.names.push_back(r.state.names[f]);
  return x;
}

// A read and the text it was read from: the result's views point into the text.
struct Read {
  std::string text;
  io::StepData d;
  io::StepBrepRead r;
};

void read(const std::string& text, Read& out) {
  out.text = text;
  out.d = io::parse_step(out.text);
  CAD_REQUIRE(out.d.error == io::StepParseError::none);
  out.r = io::step_read_brep(out.d);
}

// The file's lines, and for each DATA instance its line, by id (our writer puts one instance per line).
struct Lines {
  std::vector<std::string> lines;
  std::map<std::uint64_t, std::size_t> at;
};

Lines split(const std::string& text) {
  Lines s;
  std::size_t b = 0;
  while (b < text.size()) {
    const std::size_t e = text.find('\n', b);
    s.lines.push_back(text.substr(b, e - b));
    if (s.lines.back().size() > 1 && s.lines.back()[0] == '#')
      s.at[std::stoull(s.lines.back().substr(1))] = s.lines.size() - 1;
    b = e + 1;
  }
  return s;
}

std::string join(const Lines& s) {
  std::string out;
  for (const std::string& x : s.lines) out += x + "\n";
  return out;
}

// The params text of a line "#n=NAME(params);".
std::string params_of(const std::string& line) {
  const std::size_t open = line.find('(');
  return line.substr(open + 1, line.size() - open - 3);
}

std::string head_of(const std::string& line) { return line.substr(0, line.find('(') + 1); }

// Split "a,b,(c,d),e" at top-level commas.
std::vector<std::string> fields(const std::string& p) {
  std::vector<std::string> out(1);
  int depth = 0;
  bool str = false;
  for (const char c : p) {
    if (c == '\'') str = !str;
    if (!str && c == '(') ++depth;
    if (!str && c == ')') --depth;
    if (!str && depth == 0 && c == ',') {
      out.emplace_back();
      continue;
    }
    out.back() += c;
  }
  return out;
}

std::string unfields(const std::vector<std::string>& f) {
  std::string s;
  for (std::size_t i = 0; i < f.size(); ++i) s += (i ? "," : "") + f[i];
  return s;
}

std::string flip(const std::string& b) { return b == ".T." ? ".F." : ".T."; }

// Every EDGE_CURVE written the other way: vertices swapped, same_sense flipped, and every
// ORIENTED_EDGE flipped, since its orientation is relative to its edge's start and end.
std::string flip_edges(const std::string& text) {
  Lines s = split(text);
  for (std::string& line : s.lines) {
    if (line.find("=EDGE_CURVE(") != std::string::npos) {
      std::vector<std::string> f = fields(params_of(line));
      std::swap(f[1], f[2]);
      f[4] = flip(f[4]);
      line = head_of(line) + unfields(f) + ");";
    } else if (line.find("=ORIENTED_EDGE(") != std::string::npos) {
      std::vector<std::string> f = fields(params_of(line));
      f[4] = flip(f[4]);
      line = head_of(line) + unfields(f) + ");";
    }
  }
  return join(s);
}

// Every bound written the other way: orientation flipped, its loop's list reversed, each oriented
// edge in it flipped.
std::string flip_bounds(const std::string& text) {
  Lines s = split(text);
  for (std::string& line : s.lines) {
    if (line.find("_BOUND(") == std::string::npos) continue;
    std::vector<std::string> f = fields(params_of(line));
    f[2] = flip(f[2]);
    line = head_of(line) + unfields(f) + ");";
    std::string& loop = s.lines[s.at[std::stoull(f[1].substr(1))]];
    std::vector<std::string> lf = fields(params_of(loop));
    std::vector<std::string> items = fields(lf[1].substr(1, lf[1].size() - 2));
    std::string list = "(";
    for (std::size_t i = items.size(); i-- > 0;) {
      list += items[i] + (i ? "," : "");
      std::string& oe = s.lines[s.at[std::stoull(items[i].substr(1))]];
      std::vector<std::string> of = fields(params_of(oe));
      of[4] = flip(of[4]);
      oe = head_of(oe) + unfields(of) + ");";
    }
    lf[1] = list + ")";
    loop = head_of(loop) + unfields(lf) + ");";
  }
  return join(s);
}

// The DATA instance lines in reverse order.
std::string reverse_data(const std::string& text) {
  Lines s = split(text);
  std::size_t first = s.lines.size(), last = 0;
  for (std::size_t i = 0; i < s.lines.size(); ++i)
    if (!s.lines[i].empty() && s.lines[i][0] == '#') {
      first = std::min(first, i);
      last = i;
    }
  std::reverse(s.lines.begin() + static_cast<std::ptrdiff_t>(first),
               s.lines.begin() + static_cast<std::ptrdiff_t>(last) + 1);
  return join(s);
}

// text with the one line of instance id replaced by `line`.
std::string with_line(const std::string& text, std::uint64_t id, const std::string& line) {
  Lines s = split(text);
  s.lines[s.at.at(id)] = line;
  return join(s);
}

// The id of the k-th instance (file order) whose line has "=NAME(".
std::uint64_t nth(const std::string& text, std::string_view name, std::size_t k) {
  const Lines s = split(text);
  const std::string key = "=" + std::string(name) + "(";
  std::vector<std::pair<std::size_t, std::uint64_t>> v;
  for (const auto& [id, i] : s.at)
    if (s.lines[i].find(key) != std::string::npos) v.emplace_back(i, id);
  std::sort(v.begin(), v.end());
  CAD_REQUIRE(k < v.size());
  return v[k].second;
}

bool empty_result(const io::StepBrepRead& r) {
  return r.body.faces.empty() && r.body.vertices.empty() && r.body.edges.empty() && r.body.lumps.empty() &&
         r.body.planes.empty() && r.body.lines.empty() && r.names.empty();
}

const std::string kHead = "ISO-10303-21;\nHEADER;\nFILE_NAME('x');\nENDSEC;\nDATA;\n";
const std::string kTail = "ENDSEC;\nEND-ISO-10303-21;\n";

// A disc of radius 1 inch: two faces on one plane, bounded by one closed circle edge.
const std::string kDisc =
    "#10=(LENGTH_UNIT()NAMED_UNIT(*)CONVERSION_BASED_UNIT('INCH',$));\n"
    "#1=CARTESIAN_POINT('',(0.,0.,0.));\n"
    "#2=AXIS2_PLACEMENT_3D('',#1,$,$);\n"
    "#20=CARTESIAN_POINT('',(0.,1.,0.));\n"
    "#3=VERTEX_POINT('',#20);\n"
    "#4=CIRCLE('',#2,1.);\n"
    "#5=EDGE_CURVE('',#3,#3,#4,.T.);\n"
    "#6=ORIENTED_EDGE('',*,*,#5,.T.);\n"
    "#7=ORIENTED_EDGE('',*,*,#5,.F.);\n"
    "#8=EDGE_LOOP('',(#6));\n"
    "#9=EDGE_LOOP('',(#7));\n"
    "#11=FACE_OUTER_BOUND('',#8,.T.);\n"
    "#12=FACE_OUTER_BOUND('',#9,.T.);\n"
    "#13=PLANE('',#2);\n"
    "#14=ADVANCED_FACE('up',(#11),#13,.T.);\n"
    "#15=ADVANCED_FACE('down',(#12),#13,.F.);\n"
    "#16=CLOSED_SHELL('',(#14,#15));\n"
    "#17=MANIFOLD_SOLID_BREP('disc',#16);\n";

}  // namespace

CAD_TEST(round_trips) {
  for (const auto& [src, name] : {std::pair{kBracket, "bracket"}, std::pair{kChamfer, "p"}}) {
    const Export x = export_part(src, name);
    Read rd;
    read(x.text, rd);
    const io::StepBrepRead& r = rd.r;
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(r.instance == 0u && r.entity.empty());
    CAD_CHECK(eq(r.units.mm, 1.0) && eq(r.units.uncertainty, 1e-6) && eq(r.body.tol, 1e-6));
    CAD_CHECK(r.names == x.names);
    CAD_CHECK(r.names.size() == r.body.faces.size());
    CAD_CHECK(t::check_topology(r.body).empty());
    // The bracket's directions are all along axes, so it comes back byte for byte. The chamfer's
    // cone has a frame at 45 degrees, which make_plane normalizes again (its last bit may change):
    // from the second writing on, the file is stable.
    const std::string w1 = io::step_part_text(r.body, r.names, name, "0.1.0").text;
    if (std::string_view(name) == "bracket") CAD_CHECK(w1 == x.text);
    Read again;
    read(w1, again);
    CAD_REQUIRE(again.r.error == E::none);
    CAD_CHECK(io::step_part_text(again.r.body, again.r.names, name, "0.1.0").text == w1);
  }
  // The chamfer's cone is there.
  Read rd;
  const Export x = export_part(kChamfer, "p");
  read(x.text, rd);
  CAD_CHECK(rd.r.body.cones.size() == 1u && rd.r.body.cylinders.size() == 1u);
}

CAD_TEST(same_solid_other_text) {
  const Export x = export_part(kBracket, "bracket");
  // Edges and bounds written the other way give the same body, so the same file.
  for (const std::string& variant : {flip_edges(x.text), flip_bounds(x.text), flip_bounds(flip_edges(x.text))}) {
    CAD_CHECK(variant != x.text);
    Read rd;
    read(variant, rd);
    CAD_REQUIRE(rd.r.error == E::none);
    CAD_CHECK(io::step_part_text(rd.r.body, rd.r.names, "bracket", "0.1.0").text == x.text);
  }
  // In reverse file order: a valid body, records in the new file order, faces in shell order.
  const std::string rev = reverse_data(x.text);
  Read rd;
  read(rev, rd);
  CAD_REQUIRE(rd.r.error == E::none);
  CAD_CHECK(rd.r.names == x.names);
  Read orig;
  read(x.text, orig);
  CAD_REQUIRE(orig.r.error == E::none);
  const std::size_t nv = orig.r.body.vertices.size();
  CAD_REQUIRE(rd.r.body.vertices.size() == nv);
  for (std::size_t i = 0; i < nv; ++i) {
    const auto& a = rd.r.body.vertices[i].point;
    const auto& b = orig.r.body.vertices[nv - 1 - i].point;
    CAD_CHECK(eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z));
  }
  CAD_CHECK(rd.r.body.edges.size() == orig.r.body.edges.size());
  // Writing it is stable from there on.
  const std::string w1 = io::step_part_text(rd.r.body, rd.r.names, "bracket", "0.1.0").text;
  Read again;
  read(w1, again);
  CAD_REQUIRE(again.r.error == E::none);
  CAD_CHECK(io::step_part_text(again.r.body, again.r.names, "bracket", "0.1.0").text == w1);
}

CAD_TEST(hand_file) {
  const std::string text = kHead + kDisc + kTail;
  Read rd;
  read(text, rd);
  const io::StepBrepRead& r = rd.r;
  CAD_REQUIRE(r.error == E::none);
  const t::Body& b = r.body;
  CAD_CHECK(eq(r.units.mm, 25.4) && eq(b.tol, 1e-6));
  CAD_REQUIRE(b.vertices.size() == 1u && b.edges.size() == 1u && b.circles.size() == 1u &&
              b.faces.size() == 2u && b.loops.size() == 2u && b.coedges.size() == 2u && b.planes.size() == 1u);
  CAD_CHECK(eq(b.vertices[0].point.y, 25.4) && eq(b.vertices[0].tol, 1e-6));
  CAD_CHECK(eq(b.circles[0].radius, 25.4));
  // The vertex is at a quarter turn; a closed edge spans exactly one turn.
  const t::Edge& e = b.edges[0];
  CAD_CHECK(e.v0.index == 0u && e.v1.index == 0u);
  CAD_CHECK(eq(e.t0, *cad::geom::project(b.circles[0], b.vertices[0].point, 0.0)));
  CAD_CHECK(eq(e.t1, e.t0 + cad::geom::kTwoPi));
  CAD_CHECK(eq(e.tol, 1e-6));
  CAD_CHECK(!b.coedges[0].reversed && b.coedges[1].reversed);
  CAD_CHECK(b.coedges[0].partner.index == 1u && b.coedges[1].partner.index == 0u);
  CAD_CHECK(e.coedge.index == 0u);
  CAD_CHECK(b.coedges[0].next.index == 0u && b.coedges[0].prev.index == 0u);
  CAD_CHECK(!b.faces[0].reversed && b.faces[1].reversed);
  CAD_CHECK(b.faces[0].next.index == 1u && !b.faces[1].next.valid());
  CAD_CHECK(b.shells.size() == 1u && b.lumps.size() == 1u && b.first_lump.index == 0u &&
            b.lumps[0].first_shell.index == 0u && b.shells[0].first_face.index == 0u);
  CAD_CHECK(r.names == (std::vector<std::string>{"up", "down"}));
  // The edge written against its circle: same body edge, its coedges flipped relative to the file.
  const std::string flipped = with_line(text, 5, "#5=EDGE_CURVE('',#3,#3,#4,.F.);");
  Read rf;
  read(flipped, rf);
  CAD_REQUIRE(rf.r.error == E::none);
  CAD_CHECK(rf.r.body.coedges[0].reversed && !rf.r.body.coedges[1].reversed);
  CAD_CHECK(eq(rf.r.body.edges[0].t0, e.t0) && eq(rf.r.body.edges[0].t1, e.t1));
  // An ellipse: its eccentric angle, atan2(v / minor, u / major). The vertex is at an eighth turn.
  const std::string ell = with_line(with_line(text, 4, "#4=ELLIPSE('',#2,2.,0.5);"), 20,
                                    "#20=CARTESIAN_POINT('',(1.4142135623730951,0.35355339059327373,0.));");
  Read re;
  read(ell, re);
  CAD_REQUIRE(re.r.error == E::none);
  CAD_REQUIRE(re.r.body.ellipses.size() == 1u);
  const cad::math::Point3 q = re.r.body.vertices[0].point;
  const cad::geom::Ellipse& el = re.r.body.ellipses[0];
  CAD_CHECK(eq(re.r.body.edges[0].t0, std::atan2(q.y / el.minor, q.x / el.major)));
  CAD_CHECK(std::fabs(re.r.body.edges[0].t0 - 0.7853981633974483) < 1e-12);
  CAD_CHECK(eq(re.r.body.edges[0].t1, re.r.body.edges[0].t0 + cad::geom::kTwoPi));
}

CAD_TEST(errors) {
  const std::string disc = kHead + kDisc + kTail;
  auto run = [](const std::string& text, Read& out) { read(text, out); };
  {
    Read rd;
    run(with_line(disc, 10, "#10=CARTESIAN_POINT('',(0.,0.,0.));"), rd);
    CAD_CHECK(rd.r.error == E::units && rd.r.units_error == io::StepUnitsError::no_length_unit &&
              rd.r.instance == 0u && empty_result(rd.r));
  }
  {
    Read rd;
    run(with_line(disc, 17, "#17=CARTESIAN_POINT('',(0.,0.,0.));"), rd);
    CAD_CHECK(rd.r.error == E::walk && rd.r.walk_error == io::StepWalkError::no_solid && empty_result(rd.r));
  }
  {
    Read rd;
    run(with_line(disc, 7, "#7=ORIENTED_EDGE('',*,*,#5,$);"), rd);
    CAD_CHECK(rd.r.error == E::walk && rd.r.walk_error == io::StepWalkError::bad_param && rd.r.instance == 7u &&
              rd.r.entity == "ORIENTED_EDGE");
  }
  {
    // Geometry, in the order vertices, curves, surfaces.
    Read rd;
    run(with_line(with_line(disc, 4, "#4=CIRCLE('',#2,0.);"), 20, "#20=CARTESIAN_POINT('',(0.,1.));"), rd);
    CAD_CHECK(rd.r.error == E::geometry && rd.r.geom_error == io::StepGeomError::bad_param &&
              rd.r.instance == 20u && rd.r.entity == "CARTESIAN_POINT" && empty_result(rd.r));
    Read rc;
    run(with_line(with_line(disc, 4, "#4=CIRCLE('',#2,0.);"), 13, "#13=PLANE('',#1);"), rc);
    CAD_CHECK(rc.r.error == E::geometry && rc.r.geom_error == io::StepGeomError::degenerate &&
              rc.r.instance == 4u && rc.r.entity == "CIRCLE");
    Read rs;
    run(with_line(disc, 13, "#13=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#1),(#1,#1)),.UNSPECIFIED.,.F.,.F.,.F.,(2),(2),(0.,1.),(0.,1.),.UNSPECIFIED.);"), rs);
    CAD_CHECK(rs.r.error == E::geometry && rs.r.geom_error == io::StepGeomError::unsupported &&
              rs.r.instance == 13u && rs.r.entity == "B_SPLINE_SURFACE_WITH_KNOTS");
  }
  {
    // A vertex on the circle's axis has no angle.
    Read rd;
    run(with_line(disc, 3, "#3=VERTEX_POINT('',#1);"), rd);
    CAD_CHECK(rd.r.error == E::bad_vertex && rd.r.instance == 3u && rd.r.entity == "VERTEX_POINT" &&
              empty_result(rd.r));
  }
  const Export x = export_part(kBracket, "bracket");
  {
    // A line edge whose end comes before its start along the line.
    const std::uint64_t e = nth(x.text, "EDGE_CURVE", 0);
    const Lines s = split(x.text);
    std::vector<std::string> f = fields(params_of(s.lines[s.at.at(e)]));
    std::swap(f[1], f[2]);
    Read rd;
    run(with_line(x.text, e, "#" + std::to_string(e) + "=EDGE_CURVE(" + unfields(f) + ");"), rd);
    CAD_CHECK(rd.r.error == E::bad_edge && rd.r.instance == e && rd.r.entity == "EDGE_CURVE" && empty_result(rd.r));
  }
  {
    // Loops out of order, the first face's and the last face's: topology defects, the first of which
    // is named by the STEP instance of the record it is on.
    const Lines s = split(x.text);
    const std::uint64_t lp = nth(x.text, "EDGE_LOOP", 0);
    std::vector<std::string> f = fields(params_of(s.lines[s.at.at(lp)]));
    std::vector<std::string> items = fields(f[1].substr(1, f[1].size() - 2));
    std::swap(items[0], items[1]);
    f[1] = "(" + unfields(items) + ")";
    std::size_t loops = 0;
    for (const auto& kv : s.at)
      if (s.lines[kv.second].find("=EDGE_LOOP(") != std::string::npos) ++loops;
    // The last loop with at least two coedges.
    std::uint64_t lq = 0;
    std::vector<std::string> g, gi;
    for (std::size_t k = loops; k-- > 1 && gi.size() < 2;) {
      lq = nth(x.text, "EDGE_LOOP", k);
      g = fields(params_of(s.lines[s.at.at(lq)]));
      gi = fields(g[1].substr(1, g[1].size() - 2));
    }
    CAD_REQUIRE(gi.size() >= 2u);
    std::swap(gi[0], gi[1]);
    g[1] = "(" + unfields(gi) + ")";
    // The first loop is the first face's outer loop: its coedges are the body's first, in the new order.
    const std::string bad = with_line(with_line(x.text, lp, "#" + std::to_string(lp) + "=EDGE_LOOP(" + unfields(f) + ");"),
                                      lq, "#" + std::to_string(lq) + "=EDGE_LOOP(" + unfields(g) + ");");
    Read rd;
    run(bad, rd);
    CAD_REQUIRE(rd.r.error == E::invalid);
    CAD_CHECK(empty_result(rd.r));
    // The defect is check_topology's first, and the instance is the record's own.
    CAD_CHECK(rd.r.defect.code == t::DefectCode::chain);
    CAD_CHECK(rd.r.defect.kind == t::EntityKind::coedge);
    CAD_REQUIRE(rd.r.defect.index < items.size());
    CAD_CHECK(rd.r.instance == std::stoull(items[rd.r.defect.index].substr(1)) && rd.r.entity == "ORIENTED_EDGE");
  }
  {
    // A vertex moved off its edges: a geometry defect.
    const std::uint64_t v = nth(x.text, "VERTEX_POINT", 0);
    const Lines s = split(x.text);
    const std::uint64_t p = std::stoull(fields(params_of(s.lines[s.at.at(v)]))[1].substr(1));
    const std::string moved = with_line(x.text, p, "#" + std::to_string(p) + "=CARTESIAN_POINT('',(0.,0.,-0.5));");
    Read rd;
    run(moved, rd);
    CAD_REQUIRE(rd.r.error == E::invalid);
    CAD_CHECK(rd.r.defect.code == t::DefectCode::ends);
    CAD_CHECK(rd.r.defect.kind == t::EntityKind::edge);
    CAD_CHECK(rd.r.entity == "EDGE_CURVE" && rd.r.instance == nth(x.text, "EDGE_CURVE", rd.r.defect.index));
  }
}
