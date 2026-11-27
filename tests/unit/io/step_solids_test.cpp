// step_solids_test.cpp — acceptance tests for T-359: one AP242 file holding several solids
// (cad/io/step_solids.hpp: StepSolid, StepSolids, step_solids_text; D-046).
//
// - one solid: byte for byte the file step_part_text writes for it;
// - several solids: one product, each solid's B-rep in the order given under its own name, all of
//   them in the one shape representation before the world placement; the same bytes every time;
// - the uncertainty is the largest body tolerance;
// - a refused body: its check and which solid it was, no text, the first such solid winning;
// - no solids: no text and no error.
#include "cad/io/step_solids.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_part.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
namespace ops = cad::ops;
namespace topo = cad::topo;

namespace {

topo::Body block(double x, double y, double z, double tol) {
  const ops::StockBuild s = ops::make_stock({x, y, z}, tol);
  CAD_REQUIRE(s.error == ops::StockError::none);
  return s.body;
}

std::size_t count(const std::string& text, std::string_view what) {
  std::size_t n = 0;
  for (std::size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) ++n;
  return n;
}

// The whole line of `text` that contains `what` (the first one), without its '\n'.
std::string line_with(const std::string& text, std::string_view what) {
  const std::size_t at = text.find(what);
  if (at == std::string::npos) return std::string();
  const std::size_t start = text.rfind('\n', at) + 1;
  return text.substr(start, text.find('\n', at) - start);
}

// The instance number at the start of a line "#12=...".
std::string number_of(const std::string& line) { return line.substr(0, line.find('=')); }

}  // namespace

CAD_TEST(one_solid_is_the_part_file) {
  const topo::Body b = block(40.0, 30.0, 20.0, 1e-6);
  const std::vector<std::string> names(b.faces.size(), "stock.f");
  const std::vector<io::StepSolid> one = {{&b, names, "bracket"}};
  const io::StepSolids s = io::step_solids_text(one, "bracket", "0.1.0");
  const io::StepPart p = io::step_part_text(b, names, "bracket", "0.1.0");
  CAD_REQUIRE(p.check.error == io::StepBrepError::none && !p.text.empty());
  CAD_CHECK(s.check.error == io::StepBrepError::none && s.solid == 0);
  CAD_CHECK(s.text == p.text);
}

CAD_TEST(several_solids_in_one_representation) {
  const topo::Body a = block(40.0, 30.0, 20.0, 1e-6);
  const topo::Body b = block(10.0, 10.0, 5.0, 1e-6);
  const std::vector<std::string> na(a.faces.size(), "a.f");
  const std::vector<std::string> nb(b.faces.size(), "b.f");
  const std::vector<io::StepSolid> two = {{&a, na, "left"}, {&b, nb, "it's"}, {&a, na, "right"}};
  const io::StepSolids s = io::step_solids_text(two, "enclosure", "0.1.0");
  CAD_REQUIRE(s.check.error == io::StepBrepError::none && s.solid == 0 && !s.text.empty());
  // One product, named after the assembly; three solids, each under its own name (through
  // step_string: the apostrophe is doubled), in the order given.
  CAD_CHECK(count(s.text, "=PRODUCT(") == 1 && line_with(s.text, "=PRODUCT(").find("'enclosure','enclosure'") != std::string::npos);
  CAD_CHECK(count(s.text, "MANIFOLD_SOLID_BREP(") == 3);
  const std::size_t l = s.text.find("MANIFOLD_SOLID_BREP('left',");
  const std::size_t m = s.text.find("MANIFOLD_SOLID_BREP('it''s',");
  const std::size_t r = s.text.find("MANIFOLD_SOLID_BREP('right',");
  CAD_CHECK(l != std::string::npos && m != std::string::npos && r != std::string::npos && l < m && m < r);
  // One shape representation lists the three solids in that order, then the world placement.
  CAD_CHECK(count(s.text, "ADVANCED_BREP_SHAPE_REPRESENTATION(") == 1);
  CAD_CHECK(count(s.text, "SHAPE_DEFINITION_REPRESENTATION(") == 1);
  const std::string rep = line_with(s.text, "ADVANCED_BREP_SHAPE_REPRESENTATION(");
  const std::string want = "ADVANCED_BREP_SHAPE_REPRESENTATION('enclosure',(" +
                           number_of(line_with(s.text, "MANIFOLD_SOLID_BREP('left',")) + "," +
                           number_of(line_with(s.text, "MANIFOLD_SOLID_BREP('it''s',")) + "," +
                           number_of(line_with(s.text, "MANIFOLD_SOLID_BREP('right',")) + ",#";
  CAD_CHECK(rep.find(want) != std::string::npos);
  // The world placement is written after the last solid, as in a part file.
  CAD_CHECK(s.text.find("MANIFOLD_SOLID_BREP('right',") < s.text.rfind("AXIS2_PLACEMENT_3D("));
  // Every solid's faces are there: three blocks, six faces each.
  CAD_CHECK(count(s.text, "ADVANCED_FACE(") == 18 && count(s.text, "CLOSED_SHELL(") == 3);
  // The same input, the same bytes; the header carries the assembly's name like a part's.
  CAD_CHECK(io::step_solids_text(two, "enclosure", "0.1.0").text == s.text);
  const std::vector<io::StepSolid> one = {{&a, na, "left"}};
  const std::string single = io::step_solids_text(one, "enclosure", "0.1.0").text;
  CAD_CHECK(s.text.substr(0, s.text.find("DATA;")) == single.substr(0, single.find("DATA;")));
  CAD_CHECK(s.text.ends_with("END-ISO-10303-21;\n"));
}

CAD_TEST(the_uncertainty_is_the_largest_tolerance) {
  const topo::Body fine = block(10.0, 10.0, 10.0, 1e-6);
  const topo::Body coarse = block(10.0, 10.0, 10.0, 0.001);
  const std::vector<std::string> n(fine.faces.size(), "f");
  const std::string want = line_with(io::step_part_text(coarse, n, "p", "0.1.0").text, "UNCERTAINTY_MEASURE_WITH_UNIT(");
  const std::string other = line_with(io::step_part_text(fine, n, "p", "0.1.0").text, "UNCERTAINTY_MEASURE_WITH_UNIT(");
  CAD_REQUIRE(!want.empty() && want != other);
  for (const std::vector<io::StepSolid>& order :
       {std::vector<io::StepSolid>{{&fine, n, "a"}, {&coarse, n, "b"}, {&fine, n, "c"}},
        std::vector<io::StepSolid>{{&coarse, n, "a"}, {&fine, n, "b"}},
        std::vector<io::StepSolid>{{&fine, n, "a"}, {&fine, n, "b"}, {&coarse, n, "c"}}}) {
    const io::StepSolids s = io::step_solids_text(order, "p", "0.1.0");
    CAD_CHECK(count(s.text, "UNCERTAINTY_MEASURE_WITH_UNIT(") == 1);
    CAD_CHECK(line_with(s.text, "UNCERTAINTY_MEASURE_WITH_UNIT(") == want);
  }
}

CAD_TEST(a_refused_body) {
  const topo::Body good = block(10.0, 10.0, 10.0, 0.001);
  topo::Body bad = good;
  bad.faces[2].surface.kind = topo::SurfaceKind::sphere;
  topo::Body worse = good;
  worse.faces[4].surface.kind = topo::SurfaceKind::sphere;
  const std::vector<std::string> n(good.faces.size(), "f");
  const std::vector<io::StepSolid> solids = {{&good, n, "a"}, {&good, n, "b"}, {&bad, n, "c"}, {&worse, n, "d"}};
  const io::StepSolids s = io::step_solids_text(solids, "p", "0.1.0");
  CAD_CHECK(s.check.error == io::StepBrepError::surface && s.check.index == 2 && s.solid == 2);
  CAD_CHECK(s.text.empty());
  const std::vector<io::StepSolid> first = {{&worse, n, "d"}, {&bad, n, "c"}};
  const io::StepSolids f = io::step_solids_text(first, "p", "0.1.0");
  CAD_CHECK(f.check.error == io::StepBrepError::surface && f.check.index == 4 && f.solid == 0 && f.text.empty());
}

CAD_TEST(no_solids) {
  const io::StepSolids s = io::step_solids_text({}, "p", "0.1.0");
  CAD_CHECK(s.check.error == io::StepBrepError::none && s.check.index == 0 && s.solid == 0 && s.text.empty());
}
