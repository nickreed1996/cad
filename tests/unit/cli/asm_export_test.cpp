// asm_export_test.cpp — acceptance tests for T-360: an assembly as the text of one STEP file
// (cad/cli/asm_export.hpp: AsmExport, asm_step_text; SPEC §6, D-046).
//
// - one solid per instance, in the order of the instance statements, named after the instance,
//   each its part's body moved by its placement; the product named after the assembly, whose
//   name is also returned; the text
//   is exactly step_solids_text of those moved bodies;
// - the parts are read through the reader, once per use, from the assembly's folder;
// - mates and fasteners are not looked at;
// - what stops it, status 1 and one error line, in the fixed order: parse, not an assembly, use,
//   instance, no instance, placement, loading the parts.
#include "cad/cli/asm_export.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/cli/asm_parts.hpp"
#include "cad/core/version.hpp"
#include "cad/io/step_solids.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/place_body.hpp"
#include "cad/topo/body.hpp"

namespace c = cad::cli;
namespace l = cad::lang;
namespace m = cad::math;

namespace {

// A block 100 x 60 x 20 with a hole of diameter 6, 10 deep, down from the top at (50, 30).
const char* kBox =
    "part \"box\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n"
    "    diameter 6\n    depth 10\n"
    "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
const char* kPlate = "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(40, 30, 5) }\n}\n";

struct Disk {
  std::vector<std::string> asked;
  c::ReadFile reader() {
    return [this](const std::string& path, std::string& text) {
      asked.push_back(path);
      if (path == "w/box.part") {
        text = kBox;
        return true;
      }
      if (path == "w/sub/plate.part") {
        text = kPlate;
        return true;
      }
      if (path == "w/broken.part") {
        text = "part \"b\" {\n";
        return true;
      }
      return false;
    };
  }
};

cad::model::PartState build(const char* src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  cad::model::BuildResult r = cad::model::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == cad::model::BuildError::none);
  return r.state;
}

std::size_t count(const std::string& text, std::string_view what) {
  std::size_t n = 0;
  for (std::size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) ++n;
  return n;
}

const char* kUses =
    "assembly \"enclosure\" {\n"                               // 1
    "  use part box from \"box.part\"\n"                       // 2
    "  use part plate from \"sub/plate.part\"\n";              // 3

c::AsmExport run(const std::string& rest, std::vector<std::string>* asked = nullptr) {
  Disk disk;
  const c::AsmExport r = c::asm_step_text(std::string(kUses) + rest + "}\n", "w/e.asm", disk.reader());
  if (asked != nullptr) *asked = disk.asked;
  return r;
}

bool stops(const std::string& rest, const std::string& line) {
  const c::AsmExport r = run(rest);
  return r.status == 1 && r.text.empty() && r.asm_name.empty() && r.err == line;
}

}  // namespace

CAD_TEST(one_solid_per_instance) {
  std::vector<std::string> asked;
  const c::AsmExport r = run("  instance plate \"lid\" at(10, 10, 20)\n"       // 4
                             "  instance box \"base\" at(0, 0, 0)\n"           // 5
                             "  instance box \"second\" at(200, 0, 0)\n",      // 6
                             &asked);
  CAD_REQUIRE(r.status == 0 && r.err.empty() && !r.text.empty());
  CAD_CHECK(r.asm_name == "enclosure");
  // Each use is read once, in the order of the uses, from the assembly's folder.
  CAD_CHECK(asked == std::vector<std::string>({"w/box.part", "w/sub/plate.part"}));
  // Exactly the file of the three bodies, moved, in instance order, under the instances' names.
  const cad::model::PartState box = build(kBox);
  const cad::model::PartState plate = build(kPlate);
  const cad::topo::Body lid = cad::ops::placed_body(plate.body, m::translation(m::Vec3{10.0, 10.0, 20.0}));
  const cad::topo::Body base = cad::ops::placed_body(box.body, m::Transform{});
  const cad::topo::Body second = cad::ops::placed_body(box.body, m::translation(m::Vec3{200.0, 0.0, 0.0}));
  const std::vector<cad::io::StepSolid> solids = {
      {&lid, plate.names, "lid"}, {&base, box.names, "base"}, {&second, box.names, "second"}};
  const cad::io::StepSolids want = cad::io::step_solids_text(solids, "enclosure", cad::core::version());
  CAD_REQUIRE(want.check.error == cad::io::StepBrepError::none && !want.text.empty());
  CAD_CHECK(r.text == want.text);
  CAD_CHECK(count(r.text, "MANIFOLD_SOLID_BREP(") == 3 && count(r.text, "=PRODUCT('enclosure','enclosure'") == 1);
  CAD_CHECK(r.text.find("MANIFOLD_SOLID_BREP('lid',") < r.text.find("MANIFOLD_SOLID_BREP('base',"));
}

CAD_TEST(placements_use_units_params_and_rotation) {
  // 20 cm up through a param, and a half turn: the text differs from the unturned one and from the
  // one in millimetres, and is the same every time.
  const std::string turned = "  units cm\n  param h = 2\n"
                             "  instance box \"base\" at(0, 0, 0)\n"
                             "  instance box \"upper\" at(10, 6, h) rotate(Z, 180deg)\n";
  const c::AsmExport a = run(turned);
  CAD_REQUIRE(a.status == 0 && !a.text.empty());
  CAD_CHECK(run(turned).text == a.text);
  const c::AsmExport plain = run("  units cm\n  param h = 2\n"
                                 "  instance box \"base\" at(0, 0, 0)\n"
                                 "  instance box \"upper\" at(10, 6, h)\n");
  const c::AsmExport mm = run("  param h = 2\n"
                              "  instance box \"base\" at(0, 0, 0)\n"
                              "  instance box \"upper\" at(10, 6, h) rotate(Z, 180deg)\n");
  CAD_REQUIRE(plain.status == 0 && mm.status == 0);
  CAD_CHECK(plain.text != a.text && mm.text != a.text && plain.text.size() > 1000);
  // The half turn about Z at (100, 60, 20) mm puts the upper box exactly over the base, 20 up: the
  // file of the box's body under that transform.
  const cad::model::PartState box = build(kBox);
  m::Transform half;
  half.linear.m[0][0] = -1.0;
  half.linear.m[1][1] = -1.0;
  half.translation = m::Vec3{100.0, 60.0, 20.0};
  const cad::topo::Body base = cad::ops::placed_body(box.body, m::Transform{});
  const cad::topo::Body upper = cad::ops::placed_body(box.body, half);
  const std::vector<cad::io::StepSolid> solids = {{&base, box.names, "base"}, {&upper, box.names, "upper"}};
  CAD_CHECK(a.text == cad::io::step_solids_text(solids, "enclosure", cad::core::version()).text);
}

CAD_TEST(mates_and_fasteners_are_not_looked_at) {
  // A mate that fails and a fastener into a face that is not there do not stop an export; neither
  // does a mate statement that cannot be read.
  const std::string body = "  instance box \"base\" at(0, 0, 0)\n";
  const c::AsmExport plain = run(body);
  const c::AsmExport with = run(body + "  mate coincident(base.stock.top, base.stock.bottom)\n"
                                       "  mate glued(base.a, nobody.b)\n"
                                       "  fastener \"ISO 4762 M5x12\" \"s1\" into base.q.bore\n");
  CAD_REQUIRE(plain.status == 0 && !plain.text.empty());
  CAD_CHECK(with.status == 0 && with.err.empty() && with.text == plain.text);
}

CAD_TEST(what_stops_the_export) {
  {
    Disk disk;
    const c::AsmExport r = c::asm_step_text("assembly \"e\" {\n", "w/e.asm", disk.reader());
    CAD_CHECK(r.status == 1 && r.text.empty() && r.err == "w/e.asm:2:1: error: expected '}'\n");
    const c::AsmExport p = c::asm_step_text(kPlate, "w/p.part", disk.reader());
    CAD_CHECK(p.status == 1 && p.text.empty() && p.err == "w/p.part:1:1: error: not an assembly\n");
    CAD_CHECK(disk.asked.empty());
  }
  CAD_CHECK(stops("  use part x from \"x.step\"\n  instance nobody \"a\" at(0, 0, 0)\n",
                  "w/e.asm:4:3: error: use: bad_path\n"));
  CAD_CHECK(stops("  instance nobody \"a\" at(0, 0, 0)\n", "w/e.asm:4:3: error: instance: unknown_part\n"));
  // No instance: nothing to write. Reported at the assembly statement, before any file is read.
  std::vector<std::string> asked;
  const c::AsmExport none = run("  use part gone from \"gone.part\"\n", &asked);
  CAD_CHECK(none.status == 1 && none.text.empty() &&
            none.err == "w/e.asm:1:1: error: nothing to export: the assembly has no instance\n");
  CAD_CHECK(asked.empty());
  // No instance is said before the units and params are looked at.
  CAD_CHECK(stops("  param h = nothing\n", "w/e.asm:1:1: error: nothing to export: the assembly has no instance\n"));
  const c::AsmExport param = run("  param h = nothing\n  instance box \"base\" at(0, 0, 0)\n");
  CAD_CHECK(param.status == 1 && param.text.empty() && param.err.starts_with("w/e.asm:4:"));
  // A placement that cannot be evaluated: before any file is read.
  const c::AsmExport place = run("  instance box \"base\" at(0, 0, nothing)\n", &asked);
  CAD_CHECK(place.status == 1 && place.text.empty() && place.err.starts_with("w/e.asm:4:") &&
            place.err.find(": error: instance: ") != std::string::npos && asked.empty());
  // A part that cannot be read, and one that does not parse: load_used_parts' lines.
  CAD_CHECK(stops("  use part gone from \"gone.part\"\n  instance box \"base\" at(0, 0, 0)\n",
                  "w/e.asm:4:3: error: use: cannot read 'w/gone.part'\n"));
  CAD_CHECK(stops("  use part b from \"broken.part\"\n  instance box \"base\" at(0, 0, 0)\n",
                  "w/broken.part:2:1: error: expected '}'\n"));
}
