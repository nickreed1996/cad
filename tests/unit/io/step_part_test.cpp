// step_part_test.cpp — acceptance tests for T-169: step_part_text in cad/io/step_part.hpp, the
// whole AP242 file of one named part: product structure, units and context around the B-rep
// (docs/algorithms/step.md, "Product structure, units and context").
//
// - a stock block: the header (part name, version), the 14 product/unit/context instances exactly,
//   then the B-rep exactly as step_brep writes it after them, then the world placement, the
//   ADVANCED_BREP_SHAPE_REPRESENTATION and the SHAPE_DEFINITION_REPRESENTATION, then the trailer;
//   the uncertainty is the body tolerance; the part name through step_string everywhere it appears;
// - the same input gives the same bytes;
// - a refused body: the check returned, empty text.
#include "cad/io/step_part.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/ops/stock.hpp"

namespace io = cad::io;
namespace ops = cad::ops;
namespace topo = cad::topo;

namespace {

std::vector<std::string> split_lines(const std::string& s) {
  std::vector<std::string> out;
  std::size_t start = 0;
  while (start < s.size()) {
    const std::size_t end = s.find('\n', start);
    if (end == std::string::npos) {
      out.push_back(s.substr(start));
      break;
    }
    out.push_back(s.substr(start, end - start));
    start = end + 1;
  }
  return out;
}

std::vector<std::string> block_names() {
  return {"stock.top", "stock.bottom", "stock.front", "stock.right", "stock.back", "stock.left"};
}

}  // namespace

CAD_TEST(stock_block_file) {
  const ops::StockBuild s = ops::make_stock({40.0, 30.0, 20.0}, 1e-6);
  CAD_CHECK(s.error == ops::StockError::none);
  const topo::Body& b = s.body;
  std::vector<std::string> names = block_names();
  names.resize(b.faces.size(), "x");
  const io::StepPart p = io::step_part_text(b, names, "bracket", "0.1.0");
  CAD_CHECK(p.check.error == io::StepBrepError::none);
  const std::vector<std::string> lines = split_lines(p.text);
  CAD_CHECK(p.text.size() > 0 && p.text.back() == '\n');
  CAD_CHECK(p.text.find('\r') == std::string::npos);

  const std::vector<std::string> head = {
      "ISO-10303-21;",
      "HEADER;",
      "FILE_DESCRIPTION(('cad part'),'2;1');",
      "FILE_NAME('bracket','1970-01-01T00:00:00',(''),(''),'cad 0.1.0','cad','');",
      "FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));",
      "ENDSEC;",
      "DATA;",
      "#1=APPLICATION_CONTEXT('managed model based 3d engineering');",
      "#2=APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2011,#1);",
      "#3=PRODUCT_CONTEXT('',#1,'mechanical');",
      "#4=PRODUCT('bracket','bracket','',(#3));",
      "#5=PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#4));",
      "#6=PRODUCT_DEFINITION_FORMATION('','',#4);",
      "#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');",
      "#8=PRODUCT_DEFINITION('design','',#6,#7);",
      "#9=PRODUCT_DEFINITION_SHAPE('','',#8);",
      "#10=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));",
      "#11=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));",
      "#12=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());",
      "#13=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#10,'distance_accuracy_value','confusion accuracy');",
      "#14=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#13)) "
      "GLOBAL_UNIT_ASSIGNED_CONTEXT((#10,#11,#12)) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'));",
  };
  CAD_CHECK(lines.size() > head.size());
  for (std::size_t i = 0; i < head.size() && i < lines.size(); ++i) CAD_CHECK(lines[i] == head[i]);

  // The B-rep exactly as step_brep writes it after 14 instances.
  io::StepFile expected;
  for (int i = 0; i < 14; ++i) io::step_add(expected, "X");
  const io::StepBrep r = io::step_brep(expected, b, names, "bracket");
  CAD_CHECK(r.check.error == io::StepBrepError::none);
  const std::size_t brep_count = expected.instances.size() - 14;
  CAD_CHECK(lines.size() == head.size() + brep_count + 8);  // 6 instances, ENDSEC, trailer
  for (std::size_t k = 14; k < expected.instances.size(); ++k) {
    const std::size_t li = head.size() + (k - 14);
    CAD_CHECK(li < lines.size() && lines[li] == "#" + std::to_string(k + 1) + "=" + expected.instances[k] + ";");
  }

  const int solid = r.solid;
  const int w = solid + 4;  // the world placement: point, direction, direction, placement
  const std::vector<std::string> tail = {
      "#" + std::to_string(solid + 1) + "=CARTESIAN_POINT('',(0.,0.,0.));",
      "#" + std::to_string(solid + 2) + "=DIRECTION('',(0.,0.,1.));",
      "#" + std::to_string(solid + 3) + "=DIRECTION('',(1.,0.,0.));",
      "#" + std::to_string(w) + "=AXIS2_PLACEMENT_3D('',#" + std::to_string(solid + 1) + ",#" +
          std::to_string(solid + 2) + ",#" + std::to_string(solid + 3) + ");",
      "#" + std::to_string(w + 1) + "=ADVANCED_BREP_SHAPE_REPRESENTATION('bracket',(#" + std::to_string(solid) +
          ",#" + std::to_string(w) + "),#14);",
      "#" + std::to_string(w + 2) + "=SHAPE_DEFINITION_REPRESENTATION(#9,#" + std::to_string(w + 1) + ");",
      "ENDSEC;",
      "END-ISO-10303-21;",
  };
  const std::size_t t0 = head.size() + brep_count;
  for (std::size_t i = 0; i < tail.size(); ++i) {
    CAD_CHECK(t0 + i < lines.size() && lines[t0 + i] == tail[i]);
  }
  CAD_CHECK(p.text.find("ADVANCED_FACE('stock.top',") != std::string::npos);
}

CAD_TEST(names_and_tolerance) {
  const ops::StockBuild s = ops::make_stock({10.0, 10.0, 10.0}, 0.001);
  std::vector<std::string> names(s.body.faces.size(), "f");
  const io::StepPart p = io::step_part_text(s.body, names, "o'clock", "2.0.0");
  CAD_CHECK(p.check.error == io::StepBrepError::none);
  CAD_CHECK(p.text.find("FILE_NAME('o''clock',") != std::string::npos);
  CAD_CHECK(p.text.find("'cad 2.0.0'") != std::string::npos);
  CAD_CHECK(p.text.find("=PRODUCT('o''clock','o''clock','',(#3));\n") != std::string::npos);
  CAD_CHECK(p.text.find("=MANIFOLD_SOLID_BREP('o''clock',#") != std::string::npos);
  CAD_CHECK(p.text.find("=ADVANCED_BREP_SHAPE_REPRESENTATION('o''clock',(#") != std::string::npos);
  CAD_CHECK(p.text.find("LENGTH_MEASURE(0.001)") != std::string::npos);
  CAD_CHECK(io::step_part_text(s.body, names, "o'clock", "2.0.0").text == p.text);  // same bytes
}

CAD_TEST(refused) {
  ops::StockBuild s = ops::make_stock({10.0, 10.0, 10.0}, 0.001);
  s.body.faces[2].surface.kind = topo::SurfaceKind::sphere;
  std::vector<std::string> names(s.body.faces.size(), "f");
  const io::StepPart p = io::step_part_text(s.body, names, "p", "0.1.0");
  CAD_CHECK(p.check.error == io::StepBrepError::surface);
  CAD_CHECK(p.check.index == 2);
  CAD_CHECK(p.text.empty());
}
