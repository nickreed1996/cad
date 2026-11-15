// step_file_test.cpp — acceptance tests for T-165: StepFile, step_add, step_ref, step_list,
// step_entity and step_file_text in cad/io/step_file.hpp, the instance counter and the whole text of
// an ISO 10303-21 (STEP) file (docs/algorithms/step.md, "File structure").
//
// - step_ref: "#" and the number;
// - step_list: empty, one and several items, no spaces;
// - step_entity: the type then the attribute list;
// - step_add: numbers 1, 2, 3 in order, the text kept as given;
// - step_file_text: the exact text of an empty file and of a two-instance file, byte for byte; the
//   part name and version through step_string (quote doubled, non-ASCII escaped); "\n" line ends
//   only; the same input gives the same bytes.
#include "cad/io/step_file.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

namespace io = cad::io;

namespace {

const std::string kHeaderStart = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('cad part'),'2;1');\n";
const std::string kSchema =
    "FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));\n"
    "ENDSEC;\nDATA;\n";
const std::string kTrailer = "ENDSEC;\nEND-ISO-10303-21;\n";

}  // namespace

CAD_TEST(ref_and_list) {
  CAD_CHECK(io::step_ref(1) == "#1");
  CAD_CHECK(io::step_ref(42) == "#42");
  CAD_CHECK(io::step_ref(100000) == "#100000");
  const std::vector<std::string> none;
  const std::vector<std::string> one = {"#7"};
  const std::vector<std::string> three = {"#1", "#2", "#3"};
  CAD_CHECK(io::step_list(none) == "()");
  CAD_CHECK(io::step_list(one) == "(#7)");
  CAD_CHECK(io::step_list(three) == "(#1,#2,#3)");
}

CAD_TEST(entity) {
  const std::vector<std::string> point = {"''", "(0.,1.5,-2.)"};
  CAD_CHECK(io::step_entity("CARTESIAN_POINT", point) == "CARTESIAN_POINT('',(0.,1.5,-2.))");
  const std::vector<std::string> none;
  CAD_CHECK(io::step_entity("LENGTH_UNIT", none) == "LENGTH_UNIT()");
  const std::vector<std::string> edge = {"''", "#1", "#2", "#3", ".T."};
  CAD_CHECK(io::step_entity("EDGE_CURVE", edge) == "EDGE_CURVE('',#1,#2,#3,.T.)");
}

CAD_TEST(add_numbers_in_order) {
  io::StepFile f;
  CAD_CHECK(f.instances.empty());
  CAD_CHECK(io::step_add(f, "CARTESIAN_POINT('',(0.,0.,0.))") == 1);
  CAD_CHECK(io::step_add(f, "DIRECTION('',(0.,0.,1.))") == 2);
  CAD_CHECK(io::step_add(f, "AXIS2_PLACEMENT_3D('',#1,#2,$)") == 3);
  CAD_CHECK(f.instances.size() == 3);
  CAD_CHECK(f.instances[0] == "CARTESIAN_POINT('',(0.,0.,0.))");
  CAD_CHECK(f.instances[2] == "AXIS2_PLACEMENT_3D('',#1,#2,$)");
}

CAD_TEST(file_text_empty) {
  const io::StepFile f;
  const std::string expected =
      kHeaderStart + "FILE_NAME('bracket','1970-01-01T00:00:00',(''),(''),'cad 0.1.0','cad','');\n" +
      kSchema + kTrailer;
  CAD_CHECK(io::step_file_text(f, "bracket", "0.1.0") == expected);
}

CAD_TEST(file_text_instances) {
  io::StepFile f;
  io::step_add(f, "CARTESIAN_POINT('',(0.,0.,0.))");
  io::step_add(f, "VERTEX_POINT('',#1)");
  const std::string expected =
      kHeaderStart + "FILE_NAME('plate','1970-01-01T00:00:00',(''),(''),'cad 2.3.4','cad','');\n" +
      kSchema + "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=VERTEX_POINT('',#1);\n" + kTrailer;
  const std::string text = io::step_file_text(f, "plate", "2.3.4");
  CAD_CHECK(text == expected);
  CAD_CHECK(text.find('\r') == std::string::npos);
  CAD_CHECK(io::step_file_text(f, "plate", "2.3.4") == text);  // same input, same bytes
}

CAD_TEST(file_text_names_escaped) {
  const io::StepFile f;
  const std::string quoted = io::step_file_text(f, "it's", "0.1.0");
  CAD_CHECK(quoted.find("FILE_NAME('it''s','1970-01-01T00:00:00',") != std::string::npos);
  const std::string accent = io::step_file_text(f, "caf\xC3\xA9", "1.0.0-\xC3\xA9");
  CAD_CHECK(accent.find("FILE_NAME('caf\\X2\\00E9\\X0\\','1970-01-01T00:00:00',(''),(''),"
                        "'cad 1.0.0-\\X2\\00E9\\X0\\','cad','');\n") != std::string::npos);
  CAD_CHECK(io::step_file_text(f, "", "0.1.0").find("FILE_NAME('',") != std::string::npos);
}
